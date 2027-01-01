/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief A controller of a Long Range network, after the Long Range Network Layer Test
 *	  Specification (5008); what an end node has to do is tested with the application.
 *
 * Radio B carries the controller. Radio A carries a node scripted by the test on a bare MAC, and
 * radio C records what is sent on both channels of Long Range.
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/zwave/controller.h>
#include "zwave_bridge.h"
#include "zwave_test.h"

#define MAX_LOG 96
#include "peer.h"
#include "zwave_radio_remote.h"

/** How long the controller may take to answer. */
#define SETTLE                    K_MSEC(300)
/** Z-Wave Long Range Command Class, and its commands (5006 clause 6.3.1). */
#define CC_LR                     0x04
#define LR_NOP                    0x00
#define LR_NIF                    0x01
#define LR_REQUEST_NIF            0x02
#define LR_ASSIGN_IDS             0x03
#define LR_EXCLUDE                0x23
#define LR_INCLUDED               0x26
#define LR_PRIME                  0x27
#define LR_INCLUDE                0x28
#define LR_CONFIRM                0x29
#define LR_COMPLETE               0x2A
/** HomeID the node asks on, from its DSK (5006 Figure 4.11). */
#define NWI_HOME_ID               0xC5556660U
/** Bytes 13 to 16 of its DSK, and the HomeID the answer comes on (5006 Figure 4.12). */
#define DSK_BYTES                 0x12345679U
#define AUTH_HOME_ID              0xD2345678U
/** HomeID of a network that is not the controller's. */
#define FOREIGN_HOME_ID           0xC1234562U
/** NodeID the node has there. */
#define FOREIGN_ID                0x123
/** NodeID of the first node of a new network. */
#define FIRST_ID                  ZWAVE_NODE_ID_LR_MIN
/** Generic Device Classes. */
#define GENERIC_SWITCH            0x10
#define GENERIC_STATIC_CONTROLLER 0x02
/** nwkAssignIDConfirmationRetries (5006 Table 6.14). */
#define CONFIRM_RETRIES           10
/** nwkNonSecureInclusionCommandTimeout, in ms. */
#define STEP_TIMEOUT_MS           10000
/** nwkMinTransmitAttempts. */
#define MIN_ATTEMPTS              3
/** nwkLRExcludeRequestForeignNetBackOff, and the delay that may be added to it, in ms. */
#define FOREIGN_WAIT_MS           1000
#define FOREIGN_VARY_MS           900

static const struct device *const radio_a = DEVICE_DT_GET(DT_NODELABEL(radio_a));
static const struct device *const radio_b = DEVICE_DT_GET(DT_NODELABEL(radio_b));
static const struct device *const radio_c = DEVICE_DT_GET(DT_NODELABEL(radio_c));

/** The scripted node and the recorder. */
static struct peer node, air;

static struct zwave_nwk nwk;
static struct zwave_ctl ctl;
/** HomeID of the controller's network. */
static uint32_t home;

/** Last controller event that is not @ref ZWAVE_CTL_EVT_NODE_FOUND. */
static enum zwave_ctl_event last_event;
static uint16_t last_event_id;
static K_SEM_DEFINE(event_sem, 0, K_SEM_MAX_LIMIT);
/** What the smart_start callback told last. */
static struct {
	uint32_t nwi_home_id;
	bool included;
	bool lr;
	int count;
} told;

static const struct zwave_nwk_node_info ctl_info = {
	.basic = ZWAVE_NWK_BASIC_STATIC_CONTROLLER,
	.generic = GENERIC_STATIC_CONTROLLER,
};

static void ctl_event(struct zwave_ctl *c, enum zwave_ctl_event event, uint16_t node_id)
{
	ARG_UNUSED(c);

	if (event != ZWAVE_CTL_EVT_NODE_FOUND) {
		last_event = event;
		last_event_id = node_id;
		k_sem_give(&event_sem);
	}
}

static void ctl_smart_start(struct zwave_ctl *c, uint32_t nwi_home_id,
			    const struct zwave_ctl_nif *nif, bool lr)
{
	ARG_UNUSED(c);

	told.nwi_home_id = nwi_home_id;
	told.included = nif == NULL;
	told.lr = lr;
	told.count++;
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
static const struct zwave_ctl_cb ctl_cb = {.event = ctl_event, .smart_start = ctl_smart_start};

/** Take the NodeID and HomeID of an Assign IDs Command, as a node does. */
static void take_ids(struct peer *p, const struct zwave_mac_frame *f)
{
	if (f->payload_len >= 8 && f->payload[0] == CC_LR && f->payload[1] == LR_ASSIGN_IDS) {
		(void)zwave_mac_set_address(&p->mac, sys_get_be32(&f->payload[4]),
					    sys_get_be16(&f->payload[2]));
	}
}

/** Start a scripted node, the recorder and the controller with a new network on a plan. */
static void start(enum zwave_radio_region ctl_region, enum zwave_radio_region region)
{
	int err;
	peer_start(&node, radio_a, NWI_HOME_ID, ZWAVE_NODE_ID_UNINIT);
	peer_region(&node, region);
	peer_start(&air, radio_c, 0, ZWAVE_NODE_ID_UNINIT);
	peer_region(&air, region);
	zwave_mac_set_promiscuous(&air.mac, true);
	err = zwave_ctl_init(&ctl, &nwk, radio_b, &ctl_info, &nwk_cb, &ctl_cb);
	TEST_ASSERT(err == 0, "zwave_ctl_init failed (err %d)", err);
	err = zwave_mac_set_region(&nwk.mac, ctl_region);
	TEST_ASSERT(err == 0, "zwave_mac_set_region failed (err %d)", err);
	err = zwave_ctl_start(&ctl);
	TEST_ASSERT(err == 0, "zwave_ctl_start failed (err %d)", err);
	home = zwave_nwk_home_id(&nwk);
}

static void before(void)
{
	start(ZWAVE_RADIO_REGION_US_LR_A, ZWAVE_RADIO_REGION_US_LR);
}

/** Send from the scripted node, with its NodeID and HomeID. */
static int node_send(uint16_t dst, const uint8_t *data, uint8_t len)
{
	const struct zwave_mac_tx tx = {
		.dst = dst,
		.seq = ++node.seq,
		.ack_req = dst != ZWAVE_NODE_ID_LR_BROADCAST,
		.rate = ZWAVE_RADIO_RATE_LR1,
		.payload = data,
		.payload_len = len,
	};

	return zwave_mac_send(&node.mac, &tx);
}

/** Broadcast a command that describes the node, after its NWI HomeID where one is asked on. */
static void node_info(uint8_t cmd)
{
	/* Listening, beam capable, 100 kbit/s, a Binary Switch with two Command Classes. */
	const uint8_t nif[] = {CC_LR, cmd, 0x80, 0x10, 0x02, GENERIC_SWITCH, 0x00, 2, 0x5E, 0x25};

	air.log_len = 0;
	TEST_ASSERT(node_send(ZWAVE_NODE_ID_LR_BROADCAST, nif, sizeof(nif)) == 0,
		    "node_send(ZWAVE_NODE_ID_LR_BROADCAST, nif, sizeof(nif)) is not 0");
}

/** The @p nth command of Long Range that the recorder heard, or NULL. */
static const struct logged *heard(uint8_t cmd, int nth)
{
	for (size_t i = 0; i < air.log_len; i++) {
		const struct logged *l = &air.log[i];

		if (l->rate == ZWAVE_RADIO_RATE_LR1 && l->len >= 2 && l->data[0] == CC_LR &&
		    l->data[1] == cmd && l->src == ZWAVE_CTL_NODE_ID && nth-- == 0) {
			return l;
		}
	}

	return NULL;
}

/** How many frames with other sequence numbers the controller sent with this command. */
static int count(uint8_t cmd)
{
	const struct logged *l;
	int n = 0, seq = -1;

	for (int i = 0; (l = heard(cmd, i)) != NULL; i++) {
		if (l->seq != seq) {
			seq = l->seq;
			n++;
		}
	}

	return n;
}

/** Wait for a controller event. */
static void expect(enum zwave_ctl_event event, uint16_t node_id, k_timeout_t timeout)
{
	TEST_ASSERT(k_sem_take(&event_sem, timeout) == 0, "no event");
	TEST_ASSERT(last_event == event, "event %d", last_event);
	TEST_ASSERT(last_event_id == node_id, "NodeID %u", last_event_id);
}

/** Listen for SmartStart, once the controller has told the classic network. */
static void listen(void)
{
	int err;
	err = zwave_ctl_smart_start(&ctl, true);
	TEST_ASSERT(err == 0, "zwave_ctl_smart_start failed (err %d)", err);
	k_sleep(SETTLE);
}

/** Give the DSK of the node, once the controller has told the classic network. */
static void add(uint32_t nwi_home_id)
{
	int err;
	err = zwave_ctl_smart_start_add(&ctl, nwi_home_id, DSK_BYTES, true);
	TEST_ASSERT(err == 0, "zwave_ctl_smart_start_add failed (err %d)", err);
	k_sleep(SETTLE);
}

/** Ask to be included, as SmartStart adds the node; it then waits on the Auth HomeID. */
static void request_inclusion(void)
{
	int err;
	add(NWI_HOME_ID);
	node_info(LR_INCLUDE);
	err = zwave_mac_set_address(&node.mac, AUTH_HOME_ID, ZWAVE_NODE_ID_UNINIT);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
}

/** Add the node up to S2 bootstrapping (5006 Figure 6.5). */
static void include(void)
{
	node.hook = take_ids;
	request_inclusion();
	expect(ZWAVE_CTL_EVT_NODE_ADDED, FIRST_ID, K_SECONDS(2));
	node.hook = NULL;
	TEST_ASSERT(zwave_ctl_next_lr_node(&ctl, 0) == FIRST_ID,
		    "zwave_ctl_next_lr_node(&ctl, 0) is not FIRST_ID");
}

/** A controller without a network forms one (5008 clause 3.14). */
static void test_network_formed(void)
{
	int err;
	TEST_START("network_formed");
	before();

	struct zwave_ctl_role role;

	TEST_ASSERT(home >= 0xC0000000, "HomeID %08x", home);
	TEST_ASSERT(zwave_nwk_node_id(&nwk) == ZWAVE_CTL_NODE_ID,
		    "zwave_nwk_node_id(&nwk) is not ZWAVE_CTL_NODE_ID");
	zwave_ctl_get_role(&ctl, &role);
	TEST_ASSERT(role.primary && role.formed, "role.primary && role.formed is false");
	TEST_ASSERT(zwave_ctl_has_lr(&ctl), "zwave_ctl_has_lr(&ctl) is false");
	err = zwave_ctl_next_lr_node(&ctl, 0);
	TEST_ASSERT(err == 0, "zwave_ctl_next_lr_node failed (err %d)", err);

	ZWAVE_TEST_PASS_AND_EXIT("network_formed");
}

/** No Operation, both ways (5008 clause 3.2). */
static void test_nop(void)
{
	int err;
	TEST_START("nop");
	before();

	static const uint8_t nop[] = {CC_LR, LR_NOP};
	const struct logged *l;

	include();
	air.log_len = 0;
	err = zwave_ctl_remove_failed(&ctl, FIRST_ID);
	TEST_ASSERT(err == -EADDRINUSE, "zwave_ctl_remove_failed returned %d, not -EADDRINUSE",
		    err);
	k_sleep(SETTLE);
	l = heard(LR_NOP, 0);
	TEST_ASSERT(l != NULL, "no No Operation of Long Range");
	TEST_ASSERT(l->len == sizeof(nop), "l->len is %lld, not sizeof(nop)", (long long)(l->len));
	TEST_ASSERT(l->dst == FIRST_ID, "l->dst is %lld, not FIRST_ID", (long long)(l->dst));
	TEST_ASSERT(l->ack_req, "l->ack_req is false");

	node.log_len = 0;
	TEST_ASSERT(node_send(ZWAVE_CTL_NODE_ID, nop, sizeof(nop)) == 0, "not acknowledged");
	k_sleep(SETTLE);
	TEST_ASSERT(node.log_len == 0, "answered");

	ZWAVE_TEST_PASS_AND_EXIT("nop");
}

/** The controller's Node Information Frame (5008 clause 3.3, 5006 Table 6.4). */
static void test_node_info(void)
{
	int err;
	TEST_START("node_info");
	before();

	static const uint8_t nif[] = {CC_LR, LR_NIF, 0x80, 0x02, 0x02, GENERIC_STATIC_CONTROLLER,
				      0x00,  0};
	const uint16_t dsts[] = {FIRST_ID, ZWAVE_NODE_ID_LR_BROADCAST};

	include();
	ARRAY_FOR_EACH(dsts, i) {
		const struct logged *l;

		air.log_len = 0;
		err = zwave_nwk_send_node_info(&nwk, dsts[i]);
		TEST_ASSERT(err == 0, "zwave_nwk_send_node_info failed (err %d)", err);
		k_sleep(SETTLE);
		l = heard(LR_NIF, 0);
		TEST_ASSERT(l != NULL, "none to %u", dsts[i]);
		TEST_ASSERT(l->dst == dsts[i], "l->dst is %lld, not dsts[i]", (long long)(l->dst));
		TEST_ASSERT(l->len == sizeof(nif), "l->len is %lld, not sizeof(nif)",
			    (long long)(l->len));
		TEST_ASSERT(memcmp(l->data, nif, sizeof(nif)) == 0, "l->data differs from nif");
	}

	ZWAVE_TEST_PASS_AND_EXIT("node_info");
}

/** Request Node Information is answered when it is singlecast (5008 clause 3.4). */
static void test_request_node_info(void)
{
	int err;
	TEST_START("request_node_info");
	before();

	static const uint8_t request[] = {CC_LR, LR_REQUEST_NIF};

	include();
	air.log_len = 0;
	TEST_ASSERT(node_send(ZWAVE_CTL_NODE_ID, request, sizeof(request)) == 0,
		    "node_send(ZWAVE_CTL_NODE_ID, request, sizeof(request)) is not 0");
	k_sleep(SETTLE);
	TEST_ASSERT(heard(LR_NIF, 0) != NULL, "not answered");
	TEST_ASSERT(heard(LR_NIF, 0)->dst == FIRST_ID, "heard(LR_NIF, 0)->dst is not FIRST_ID");

	air.log_len = 0;
	TEST_ASSERT(node_send(ZWAVE_NODE_ID_LR_BROADCAST, request, sizeof(request)) == 0,
		    "node_send(...) is not 0");
	k_sleep(SETTLE);
	TEST_ASSERT(heard(LR_NIF, 0) == NULL, "answered a broadcast");

	err = zwave_mac_set_address(&node.mac, FOREIGN_HOME_ID, FIRST_ID);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	(void)node_send(ZWAVE_CTL_NODE_ID, request, sizeof(request));
	k_sleep(SETTLE);
	TEST_ASSERT(heard(LR_NIF, 0) == NULL, "answered another network");

	ZWAVE_TEST_PASS_AND_EXIT("request_node_info");
}

/** The exchange of a SmartStart inclusion (5008 clauses 3.8, 3.9, 3.11 and 3.15). */
static void check_smart_start(void)
{
	const struct logged *l;
	uint8_t ids[8] = {CC_LR, LR_ASSIGN_IDS, FIRST_ID >> 8, FIRST_ID & 0xFF};

	listen();
	node_info(LR_PRIME);
	k_sleep(SETTLE);
	TEST_ASSERT(told.count == 1, "Prime told %d times", told.count);
	TEST_ASSERT(told.nwi_home_id == NWI_HOME_ID, "told.nwi_home_id is %lld, not NWI_HOME_ID",
		    (long long)(told.nwi_home_id));
	TEST_ASSERT(told.lr && !told.included, "told.lr && !told.included is false");

	node.hook = take_ids;
	request_inclusion();
	expect(ZWAVE_CTL_EVT_NODE_ADDED, FIRST_ID, K_SECONDS(2));
	k_sleep(SETTLE);

	l = heard(LR_ASSIGN_IDS, 0);
	TEST_ASSERT(l != NULL, "no Assign IDs");
	sys_put_be32(home, &ids[4]);
	TEST_ASSERT(l->home_id == AUTH_HOME_ID, "on %08x", l->home_id);
	TEST_ASSERT(l->dst == ZWAVE_NODE_ID_UNINIT, "l->dst is %lld, not ZWAVE_NODE_ID_UNINIT",
		    (long long)(l->dst));
	TEST_ASSERT(l->ack_req, "l->ack_req is false");
	TEST_ASSERT(l->len == sizeof(ids), "l->len is %lld, not sizeof(ids)", (long long)(l->len));
	TEST_ASSERT(memcmp(l->data, ids, sizeof(ids)) == 0, "l->data differs from ids");

	l = heard(LR_COMPLETE, 0);
	TEST_ASSERT(l != NULL, "no Inclusion Step Complete");
	TEST_ASSERT(l->home_id == home, "l->home_id is %lld, not home", (long long)(l->home_id));
	TEST_ASSERT(l->dst == FIRST_ID, "l->dst is %lld, not FIRST_ID", (long long)(l->dst));
	TEST_ASSERT(l->len == 2, "l->len is %lld, not 2", (long long)(l->len));
	TEST_ASSERT(count(LR_NOP) == 0, "asked though it acknowledged");
	TEST_ASSERT(zwave_ctl_next_lr_node(&ctl, 0) == FIRST_ID,
		    "zwave_ctl_next_lr_node(&ctl, 0) is not FIRST_ID");
}

static void test_smart_start(void)
{
	TEST_START("smart_start");
	before();

	check_smart_start();

	ZWAVE_TEST_PASS_AND_EXIT("smart_start");
}

/** The same on the European plan. */
static void test_smart_start_eu(void)
{
	int err;
	TEST_START("smart_start_eu");
	before();

	err = zwave_mac_stop(&nwk.mac);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	err = zwave_mac_stop(&node.mac);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	err = zwave_mac_stop(&air.mac);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	err = zwave_mac_set_region(&nwk.mac, ZWAVE_RADIO_REGION_EU_LR_A);
	TEST_ASSERT(err == 0, "zwave_mac_set_region failed (err %d)", err);
	err = zwave_mac_start(&nwk.mac);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);
	err = zwave_mac_set_region(&node.mac, ZWAVE_RADIO_REGION_EU_LR);
	TEST_ASSERT(err == 0, "zwave_mac_set_region failed (err %d)", err);
	err = zwave_mac_start(&node.mac);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);
	err = zwave_mac_set_region(&air.mac, ZWAVE_RADIO_REGION_EU_LR);
	TEST_ASSERT(err == 0, "zwave_mac_set_region failed (err %d)", err);
	err = zwave_mac_start(&air.mac);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);
	check_smart_start();

	ZWAVE_TEST_PASS_AND_EXIT("smart_start_eu");
}

/** A node is included for its own NWI HomeID alone (5008 clause 3.15). */
static void test_smart_start_refused(void)
{
	int err;
	TEST_START("smart_start_refused");
	before();

	listen();
	node_info(LR_INCLUDE);
	k_sleep(SETTLE);
	TEST_ASSERT(heard(LR_ASSIGN_IDS, 0) == NULL, "included without its DSK");

	add(NWI_HOME_ID + 2);
	node_info(LR_INCLUDE);
	k_sleep(SETTLE);
	TEST_ASSERT(heard(LR_ASSIGN_IDS, 0) == NULL, "included for another DSK");
	err = zwave_ctl_next_lr_node(&ctl, 0);
	TEST_ASSERT(err == 0, "zwave_ctl_next_lr_node failed (err %d)", err);

	ZWAVE_TEST_PASS_AND_EXIT("smart_start_refused");
}

/** A node in a network says so, and is not included (5008 clause 3.7). */
static void test_included_info(void)
{
	int err;
	TEST_START("included_info");
	before();

	uint8_t info[6] = {CC_LR, LR_INCLUDED};

	sys_put_be32(NWI_HOME_ID, &info[2]);
	listen();
	add(NWI_HOME_ID);
	err = zwave_mac_set_address(&node.mac, FOREIGN_HOME_ID, FOREIGN_ID);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	air.log_len = 0;
	TEST_ASSERT(node_send(ZWAVE_NODE_ID_LR_BROADCAST, info, sizeof(info)) == 0,
		    "node_send(ZWAVE_NODE_ID_LR_BROADCAST, info, sizeof(info)) is not 0");
	k_sleep(SETTLE);
	TEST_ASSERT(told.count == 1, "not told");
	TEST_ASSERT(told.nwi_home_id == NWI_HOME_ID, "told.nwi_home_id is %lld, not NWI_HOME_ID",
		    (long long)(told.nwi_home_id));
	TEST_ASSERT(told.lr && told.included, "told.lr && told.included is false");
	TEST_ASSERT(heard(LR_ASSIGN_IDS, 0) == NULL, "included");

	ZWAVE_TEST_PASS_AND_EXIT("included_info");
}

/** A node that does not take its NodeID is given up (5008 clauses 3.12 and 3.15). */
static void test_assign_no_ack(void)
{
	int err;
	TEST_START("assign_no_ack");
	before();

	int64_t start;

	add(NWI_HOME_ID);
	node_info(LR_INCLUDE);
	start = k_uptime_get();
	err = zwave_mac_stop(&node.mac);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_NODE_FAILED, FIRST_ID, K_MSEC(2 * STEP_TIMEOUT_MS));
	TEST_ASSERT(k_uptime_get() - start <= STEP_TIMEOUT_MS + 500, "gave up late");
	TEST_ASSERT(IN_RANGE(count(LR_NOP), 1, CONFIRM_RETRIES), "%d No Operations", count(LR_NOP));
	TEST_ASSERT(heard(LR_COMPLETE, 0) == NULL, "heard(LR_COMPLETE, 0) is not NULL");
	err = zwave_ctl_next_lr_node(&ctl, 0);
	TEST_ASSERT(err == 0, "zwave_ctl_next_lr_node failed (err %d)", err);

	ZWAVE_TEST_PASS_AND_EXIT("assign_no_ack");
}

/** The NodeID was taken but the acknowledgement got lost: No Operation tells (5006 6.5.4.1.4). */
static void test_assign_ack_lost(void)
{
	int err;
	TEST_START("assign_ack_lost");
	before();

	add(NWI_HOME_ID);
	node_info(LR_INCLUDE);
	/* It has the NodeID already, so it does not acknowledge the Assign IDs Command. */
	err = zwave_mac_set_address(&node.mac, home, FIRST_ID);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_NODE_ADDED, FIRST_ID, K_MSEC(STEP_TIMEOUT_MS));
	k_sleep(SETTLE);
	TEST_ASSERT(heard(LR_NOP, 0) != NULL, "no No Operation of Long Range");
	TEST_ASSERT(heard(LR_COMPLETE, 0) != NULL, "heard(LR_COMPLETE, 0) is NULL");

	ZWAVE_TEST_PASS_AND_EXIT("assign_ack_lost");
}

/** A node that is gone is tried directly, then removed as failed (5008 clause 3.13). */
static void test_failing_node(void)
{
	int err;
	TEST_START("failing_node");
	before();

	static const uint8_t get[] = {0x25, 0x02};
	int sent = 0;

	include();
	err = zwave_mac_stop(&node.mac);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	air.log_len = 0;
	TEST_ASSERT(zwave_nwk_send(&nwk, FIRST_ID, get, sizeof(get)) != 0,
		    "zwave_nwk_send(&nwk, FIRST_ID, get, sizeof(get)) is but must differ from 0");
	k_sleep(SETTLE);
	for (size_t i = 0; i < air.log_len; i++) {
		TEST_ASSERT(air.log[i].dst == FIRST_ID, "air.log[i].dst is %lld, not FIRST_ID",
			    (long long)(air.log[i].dst));
		TEST_ASSERT(air.log[i].len == sizeof(get), "not direct");
		sent++;
	}
	TEST_ASSERT(sent >= MIN_ATTEMPTS, "%d transmissions", sent);
	err = zwave_ctl_remove_failed(&ctl, FIRST_ID);
	TEST_ASSERT(err == 0, "zwave_ctl_remove_failed failed (err %d)", err);
	err = zwave_ctl_next_lr_node(&ctl, 0);
	TEST_ASSERT(err == 0, "zwave_ctl_next_lr_node failed (err %d)", err);

	ZWAVE_TEST_PASS_AND_EXIT("failing_node");
}

/** A node asks to leave while the controller removes (5008 clauses 3.6 and 3.16). */
static void test_exclude(void)
{
	int err;
	TEST_START("exclude");
	before();

	uint8_t ids[8] = {CC_LR, LR_CONFIRM, FIRST_ID >> 8, FIRST_ID & 0xFF};
	const struct logged *l;

	include();
	err = zwave_ctl_remove_node(&ctl, ZWAVE_CTL_DIRECT);
	TEST_ASSERT(err == 0, "zwave_ctl_remove_node failed (err %d)", err);
	node_info(LR_EXCLUDE);
	expect(ZWAVE_CTL_EVT_NODE_REMOVED, FIRST_ID, K_SECONDS(2));
	k_sleep(SETTLE);
	l = heard(LR_CONFIRM, 0);
	TEST_ASSERT(l != NULL, "no confirmation");
	sys_put_be32(home, &ids[4]);
	TEST_ASSERT(l->dst == FIRST_ID, "l->dst is %lld, not FIRST_ID", (long long)(l->dst));
	TEST_ASSERT(l->len == sizeof(ids), "l->len is %lld, not sizeof(ids)", (long long)(l->len));
	TEST_ASSERT(memcmp(l->data, ids, sizeof(ids)) == 0, "l->data differs from ids");
	err = zwave_ctl_next_lr_node(&ctl, 0);
	TEST_ASSERT(err == 0, "zwave_ctl_next_lr_node failed (err %d)", err);

	ZWAVE_TEST_PASS_AND_EXIT("exclude");
}

/** A controller that does not remove ignores the request (5008 clause 3.6). */
static void test_exclude_not_asked(void)
{
	TEST_START("exclude_not_asked");
	before();

	include();
	node_info(LR_EXCLUDE);
	k_sleep(SETTLE);
	TEST_ASSERT(heard(LR_CONFIRM, 0) == NULL, "heard(LR_CONFIRM, 0) is not NULL");
	TEST_ASSERT(zwave_ctl_next_lr_node(&ctl, 0) == FIRST_ID,
		    "zwave_ctl_next_lr_node(&ctl, 0) is not FIRST_ID");

	ZWAVE_TEST_PASS_AND_EXIT("exclude_not_asked");
}

/** A node of another network is removed from it (5008 clauses 3.12 and 3.17). */
static void test_exclude_foreign(void)
{
	int err;
	TEST_START("exclude_foreign");
	before();

	const struct logged *l;
	int64_t asked;

	include();
	err = zwave_mac_set_address(&node.mac, FOREIGN_HOME_ID, FOREIGN_ID);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	err = zwave_ctl_remove_node(&ctl, ZWAVE_CTL_DIRECT);
	TEST_ASSERT(err == 0, "zwave_ctl_remove_node failed (err %d)", err);
	node_info(LR_EXCLUDE);
	asked = k_uptime_get();
	expect(ZWAVE_CTL_EVT_NODE_REMOVED, ZWAVE_NODE_ID_UNINIT, K_SECONDS(3));
	k_sleep(SETTLE);
	l = heard(LR_CONFIRM, 0);
	TEST_ASSERT(l != NULL, "no confirmation");
	TEST_ASSERT(IN_RANGE(l->time - asked,
			     FOREIGN_WAIT_MS + FOREIGN_VARY_MS / 2 - FOREIGN_VARY_MS / 2 + 100,
			     FOREIGN_WAIT_MS + FOREIGN_VARY_MS / 2 + FOREIGN_VARY_MS / 2 + 100),
		    "after %lld ms", l->time - asked);
	TEST_ASSERT(l->home_id == home, "not on its own HomeID");
	TEST_ASSERT(l->dst == FOREIGN_ID, "l->dst is %lld, not FOREIGN_ID", (long long)(l->dst));
	TEST_ASSERT(!l->ack_req, "l->ack_req is true");
	TEST_ASSERT(sys_get_be32(&l->data[4]) == FOREIGN_HOME_ID,
		    "sys_get_be32(&l->data[4]) is not FOREIGN_HOME_ID");
	TEST_ASSERT(zwave_ctl_next_lr_node(&ctl, 0) == FIRST_ID,
		    "zwave_ctl_next_lr_node(&ctl, 0) is not FIRST_ID");

	ZWAVE_TEST_PASS_AND_EXIT("exclude_foreign");
}

static const struct bst_test_instance controller_lr_tests[] = {
	{.test_id = "network_formed", .test_main_f = test_network_formed},
	{.test_id = "nop", .test_main_f = test_nop},
	{.test_id = "node_info", .test_main_f = test_node_info},
	{.test_id = "request_node_info", .test_main_f = test_request_node_info},
	{.test_id = "smart_start", .test_main_f = test_smart_start},
	{.test_id = "smart_start_eu", .test_main_f = test_smart_start_eu},
	{.test_id = "smart_start_refused", .test_main_f = test_smart_start_refused},
	{.test_id = "included_info", .test_main_f = test_included_info},
	{.test_id = "assign_no_ack", .test_main_f = test_assign_no_ack},
	{.test_id = "assign_ack_lost", .test_main_f = test_assign_ack_lost},
	{.test_id = "failing_node", .test_main_f = test_failing_node},
	{.test_id = "exclude", .test_main_f = test_exclude},
	{.test_id = "exclude_not_asked", .test_main_f = test_exclude_not_asked},
	{.test_id = "exclude_foreign", .test_main_f = test_exclude_foreign},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_controller_lr_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, controller_lr_tests);
}

bst_test_install_t test_installers[] = {
	zwave_bridge_install,
	test_controller_lr_install,
	NULL,
};

int main(void)
{
	bst_main();

	return 0;
}
