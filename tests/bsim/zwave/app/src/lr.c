/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief A light in a Long Range network, after the Long Range Network Layer Test Specification
 *	  (5008).
 *
 * Radio A carries the controller, on a plan with the classic channels and one of Long Range, as a
 * controller of both networks. Radio C records what is sent on both channels of Long Range.
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include "zwave_test.h"
#include <zephyr/sys/byteorder.h>
#include <zephyr/zwave/app.h>

#include "harness.h"
#include "zwave_radio_remote.h"

/** NodeID of the node under test in Long Range. */
#define NODE_LR         0x123
/** Generic Device Class: Binary Switch. */
#define GENERIC_SWITCH  0x10
/** Z-Wave Long Range Command Class, and its commands (5006 clause 6.3.1). */
#define CC_LR           0x04
#define LR_NIF          0x01
#define LR_REQUEST_NIF  0x02
#define LR_ASSIGN_IDS   0x03
#define LR_EXCLUDE      0x23
#define LR_INCLUDED     0x26
#define LR_PRIME        0x27
#define LR_INCLUDE      0x28
#define LR_CONFIRM      0x29
#define LR_COMPLETE     0x2A
/** HomeID of a controller of another network. */
#define FOREIGN_HOME_ID 0xC1234562
/** Security Class bits of S2 Unauthenticated and S2 Authenticated. */
#define KEY_UNAUTH      0x01
#define KEY_AUTH        0x02
/** Channels of Long Range. */
#define LR_CHANNELS     2
/** nwkSmartStartInclusionRequestDuration, in ms, and what it may differ (5006 Table 4.73). */
#define REQUEST_MS      4000
#define REQUEST_VARY_MS 1000
/** Most time from the first request to the second, in ms, with some slack (5006 Table 4.75). */
#define SECOND_MAX_MS   16100
/** nwkNonSecureInclusionCommandTimeout, in ms. */
#define STEP_TIMEOUT_MS 10000
/** Times a frame of Long Range is sent without an ACK: 3, and 1 on the other channel. */
#define TRANSMISSIONS   4

static const struct zwave_app_info info = {
	.generic = GENERIC_SWITCH,
	.role_type = ZWAVE_PLUS_ROLE_END_NODE_ALWAYS_ON,
	.installer_icon = 0x0701,
	.user_icon = 0x0700,
	.manufacturer_id = 0x1234,
	.product_type_id = 0x0001,
	.product_id = 0x0002,
	.firmware_id = 0x5678,
	.fw_version = 1,
};

/** The same as a node that sleeps and wakes every second. */
static struct zwave_app_info fl_info;

/** Beam that the controller sends before its frames, for nodes that wake this often, or 0. */
static uint16_t wake_up_ms;

/** Switch state set by the stack, or -1. */
static int switch_state;

static void on_switch(bool on)
{
	switch_state = on;
}

static const struct zwave_app_cb cb = {.switch_set = on_switch};

/** NodeID of the node under test now. */
static uint16_t node_id(void)
{
	return zwave_nwk_node_id(zwave_app_nwk());
}

/** Boot the node under test on the US plan, with what it stored. */
static void boot_node(void)
{
	int err;
	err = zwave_mac_stop(&zwave_app_nwk()->mac);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	k_sleep(SETTLE);
	err = zwave_app_init(radio_b, &info, &cb);
	TEST_ASSERT(err == 0, "zwave_app_init failed (err %d)", err);
	err = zwave_mac_set_region(&zwave_app_nwk()->mac, ZWAVE_RADIO_REGION_US);
	TEST_ASSERT(err == 0, "zwave_mac_set_region failed (err %d)", err);
	err = settings_load();
	TEST_ASSERT(err == 0, "settings_load failed (err %d)", err);
	err = zwave_app_resume();
	TEST_ASSERT(err == 0, "zwave_app_resume failed (err %d)", err);
}

/** A controller, a recorder and the node under test, in the network of Long Range. */
static void before(void)
{
	int err;
	harness_start(&info, &cb);
	peer_region(&ctl, ZWAVE_RADIO_REGION_US_LR_A);
	peer_region(&other, ZWAVE_RADIO_REGION_US_LR);
	zwave_mac_set_promiscuous(&other.mac, true);
	err = zwave_mac_stop(&zwave_app_nwk()->mac);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	err = zwave_mac_set_region(&zwave_app_nwk()->mac, ZWAVE_RADIO_REGION_US);
	TEST_ASSERT(err == 0, "zwave_mac_set_region failed (err %d)", err);
	err = zwave_app_start(HOME_ID, NODE_LR);
	TEST_ASSERT(err == 0, "zwave_app_start failed (err %d)", err);
	switch_state = -1;
	on_lr = true;
	requested = KEY_AUTH;
	dut = NODE_LR;
	wake_up_ms = 0;
}

/** NWI or Auth HomeID from DSK bytes (5006 Figures 4.11 and 4.12). */
static uint32_t home_id_of(const uint8_t *p)
{
	return (sys_get_be32(p) | 0xC0000000U) & ~1U;
}

/** HomeID the node asks on. */
static uint32_t nwi_home_id(void)
{
	int err;
	uint8_t dsk[ZWAVE_DSK_LEN];

	err = zwave_app_dsk(dsk);
	TEST_ASSERT(err == 0, "zwave_app_dsk failed (err %d)", err);

	return home_id_of(&dsk[8]);
}

/** HomeID the answer comes on. */
static uint32_t auth_home_id(void)
{
	int err;
	uint8_t dsk[ZWAVE_DSK_LEN];

	err = zwave_app_dsk(dsk);
	TEST_ASSERT(err == 0, "zwave_app_dsk failed (err %d)", err);

	return home_id_of(&dsk[12]);
}

/** The @p nth command of Long Range that the recorder heard on a channel, or NULL. */
static const struct logged *heard(uint8_t cmd, uint8_t channel, int nth)
{
	for (size_t i = 0; i < other.log_len; i++) {
		const struct logged *l = &other.log[i];

		if (l->rate == ZWAVE_RADIO_RATE_LR1 && l->channel == channel && l->len >= 2 &&
		    l->data[0] == CC_LR && l->data[1] == cmd && nth-- == 0) {
			return l;
		}
	}

	return NULL;
}

/** Send from the controller on a HomeID, without asserting that it is acknowledged. */
static int ctl_send_on(uint32_t home_id, uint16_t dst, bool ack, const uint8_t *data, uint8_t len)
{
	const struct zwave_mac_tx tx = {
		.wake_up_ms = wake_up_ms,
		.home_id = home_id,
		.dst = dst,
		.seq = ++ctl.seq,
		.ack_req = ack,
		.rate = ZWAVE_RADIO_RATE_LR1,
		.payload = data,
		.payload_len = len,
	};
	int ret = zwave_mac_send(&ctl.mac, &tx);

	k_sleep(SETTLE);

	return ret;
}

/** Assign IDs or Exclude Request Confirmation. */
static int send_ids(uint8_t cmd, uint32_t on_home, uint16_t dst, bool ack, uint16_t node,
		    uint32_t home)
{
	uint8_t ids[8] = {CC_LR, cmd};

	sys_put_be16(node, &ids[2]);
	sys_put_be32(home, &ids[4]);

	return ctl_send_on(on_home, dst, ack, ids, sizeof(ids));
}

/** Whether the node acknowledges No Operation at its NodeID. */
static bool answers(void)
{
	static const uint8_t nop[] = {CC_LR, 0x00};

	return ctl_send_on(0, NODE_LR, true, nop, sizeof(nop)) == 0;
}

/** Leave the network, ask for SmartStart and wait for the Inclusion Request in Long Range. */
static void request_inclusion(void)
{
	int err;
	err = zwave_app_reset_locally();
	TEST_ASSERT(err == 0, "zwave_app_reset_locally failed (err %d)", err);
	other.log_len = 0;
	err = zwave_app_smart_start();
	TEST_ASSERT(err == 0, "zwave_app_smart_start failed (err %d)", err);
	k_sleep(K_MSEC(REQUEST_MS));
	k_sleep(SETTLE);
	TEST_ASSERT(heard(LR_INCLUDE, 0, 0) != NULL, "no Inclusion Request");
}

/** Give the node its NodeID. */
static void assign(void)
{
	TEST_ASSERT(send_ids(LR_ASSIGN_IDS, auth_home_id(), 0, true, NODE_LR, HOME_ID) == 0,
		    "send_ids(...) is not 0");
	TEST_ASSERT(node_id() == NODE_LR, "node_id() is not NODE_LR");
	TEST_ASSERT(zwave_nwk_home_id(zwave_app_nwk()) == HOME_ID,
		    "zwave_nwk_home_id(zwave_app_nwk()) is not HOME_ID");
}

/** An inclusion up to S2 bootstrapping (5006 Figure 6.5). */
static void include(void)
{
	request_inclusion();
	assign();
	TEST_ASSERT(answers(), "answers() is false");
	CTL_SEND(CC_LR, LR_COMPLETE);
}

/** The node is in no network and asks for one again. */
static void check_left(void)
{
	k_sleep(SETTLE);
	TEST_ASSERT(node_id() == 0, "still included");
	TEST_ASSERT(heard(LR_PRIME, 0, 0) != NULL, "not back in SmartStart");
	TEST_ASSERT(!answers(), "answers is true");
}

/** No Operation is acknowledged (5008 clause 3.2). */
static void test_lr_nop(void)
{
	TEST_START("lr_nop");
	before();

	TEST_ASSERT(answers(), "answers() is false");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_nop");
}

/** Check what follows the Command in a Node Information Frame. */
static void check_info(const struct logged *l, uint8_t capabilities)
{
	const uint8_t *p = &l->data[2];

	/* Always listening. */
	TEST_ASSERT(*p++ == 0x80, "*p++ is %lld, not 0x80", (long long)(*p++));
	TEST_ASSERT(*p++ == capabilities, "*p++ is %lld, not capabilities", (long long)(*p++));
	/* 100 kbit/s (5006 Table 6.5). */
	TEST_ASSERT(*p++ == 0x02, "*p++ is %lld, not 0x02", (long long)(*p++));
	TEST_ASSERT(*p++ == GENERIC_SWITCH, "*p++ is %lld, not GENERIC_SWITCH", (long long)(*p++));
	TEST_ASSERT(*p++ == 0x00, "*p++ is %lld, not 0x00", (long long)(*p++));
	TEST_ASSERT(*p == l->len - (p + 1 - l->data), "Command Class List Length");
	TEST_ASSERT(memchr(p + 1, 0x9F, *p) != NULL, "no Security 2");
	for (uint8_t i = 1; i <= *p; i++) {
		TEST_ASSERT(p[i] > 0x20, "p[i] is %lld, not above 0x20", (long long)(p[i]));
	}
}

/** The answer to Request Node Information Frame, but not to a broadcast (5008 3.3 and 3.4). */
static void test_lr_node_info(void)
{
	TEST_START("lr_node_info");
	before();

	static const uint8_t request[] = {CC_LR, LR_REQUEST_NIF};
	const struct logged *l;

	CTL_SEND(CC_LR, LR_REQUEST_NIF);
	l = find(&ctl, (const uint8_t[]){CC_LR, LR_NIF}, 2);
	TEST_ASSERT(l != NULL, "l is NULL");
	TEST_ASSERT(l->dst == CTL, "l->dst is %lld, not CTL", (long long)(l->dst));
	TEST_ASSERT(l->home_id == HOME_ID, "l->home_id is %lld, not HOME_ID",
		    (long long)(l->home_id));
	check_info(l, 0x00);

	send_from(&ctl, ZWAVE_NODE_ID_LR_BROADCAST, request, sizeof(request));
	EXPECT_NONE(&ctl, CC_LR);

	/* The commands of classic Z-Wave do nothing here. */
	CTL_SEND(0x01, 0x02);
	EXPECT_NONE(&ctl, 0x01);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_node_info");
}

/** The first two requests in both networks, and when they come (5008 3.8, 3.9, 3.12 and 3.18). */
static void test_lr_smart_start_requests(void)
{
	int err;
	TEST_START("lr_smart_start_requests");
	before();

	int64_t prime = 0, request = 0;
	size_t classic = 0;

	err = zwave_app_reset_locally();
	TEST_ASSERT(err == 0, "zwave_app_reset_locally failed (err %d)", err);
	zwave_mac_set_promiscuous(&ctl.mac, true);
	ctl.log_len = 0;
	other.log_len = 0;
	err = zwave_app_smart_start();
	TEST_ASSERT(err == 0, "zwave_app_smart_start failed (err %d)", err);
	k_sleep(K_MSEC(2 * (REQUEST_MS + REQUEST_VARY_MS) + SECOND_MAX_MS));

	for (uint8_t ch = 0; ch < LR_CHANNELS; ch++) {
		const struct logged *p1 = heard(LR_PRIME, ch, 0);
		const struct logged *r1 = heard(LR_INCLUDE, ch, 0);
		const struct logged *p2 = heard(LR_PRIME, ch, 1);

		TEST_ASSERT(p1 != NULL && r1 != NULL && p2 != NULL,
			    "p1 != NULL && r1 != NULL && p2 != NULL is false");
		TEST_ASSERT(p1->home_id == nwi_home_id(), "p1->home_id is %lld, not nwi_home_id()",
			    (long long)(p1->home_id));
		TEST_ASSERT(r1->home_id == nwi_home_id(), "r1->home_id is %lld, not nwi_home_id()",
			    (long long)(r1->home_id));
		TEST_ASSERT(p1->src == 0, "p1->src is %lld, not 0", (long long)(p1->src));
		TEST_ASSERT(p1->dst == ZWAVE_NODE_ID_LR_BROADCAST,
			    "p1->dst is %lld, not ZWAVE_NODE_ID_LR_BROADCAST",
			    (long long)(p1->dst));
		TEST_ASSERT(r1->dst == ZWAVE_NODE_ID_LR_BROADCAST,
			    "r1->dst is %lld, not ZWAVE_NODE_ID_LR_BROADCAST",
			    (long long)(r1->dst));
		TEST_ASSERT(!p1->ack_req, "p1->ack_req is true");
		check_info(p1, 0x10);
		check_info(r1, 0x10);
		TEST_ASSERT(IN_RANGE(r1->time - p1->time, REQUEST_MS - REQUEST_VARY_MS,
				     REQUEST_MS + REQUEST_VARY_MS),
			    "r1->time - p1->time is out of range");
		TEST_ASSERT(p2->time - r1->time <= SECOND_MAX_MS,
			    "p2->time - r1->time is %lld, above SECOND_MAX_MS",
			    (long long)(p2->time - r1->time));
	}

	/* The classic ones come in Explore Frames. */
	for (size_t i = 0; i < ctl.log_len; i++) {
		const struct logged *l = &ctl.log[i];

		if (l->rate == ZWAVE_RADIO_RATE_LR1 || l->len < 14 || l->data[12] != 0x01) {
			continue;
		}
		TEST_ASSERT(l->home_id == nwi_home_id(), "l->home_id is %lld, not nwi_home_id()",
			    (long long)(l->home_id));
		if (classic == 0) {
			TEST_ASSERT(l->data[13] == 0x27, "l->data[13] is %lld, not 0x27",
				    (long long)(l->data[13]));
			prime = l->time;
		} else if (classic == 1) {
			TEST_ASSERT(l->data[13] == 0x28, "l->data[13] is %lld, not 0x28",
				    (long long)(l->data[13]));
			request = l->time;
			TEST_ASSERT(IN_RANGE(request - prime, REQUEST_MS - REQUEST_VARY_MS,
					     REQUEST_MS + REQUEST_VARY_MS),
				    "request - prime is out of range");
		} else if (classic == 2) {
			TEST_ASSERT(l->data[13] == 0x27, "l->data[13] is %lld, not 0x27",
				    (long long)(l->data[13]));
			TEST_ASSERT(l->time - request <= SECOND_MAX_MS,
				    "l->time - request is %lld, above SECOND_MAX_MS",
				    (long long)(l->time - request));
		}
		classic++;
	}
	TEST_ASSERT(classic >= 3, "only %zu classic requests", classic);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_smart_start_requests");
}

/** Join with S2 Authenticated, then work as a light (5008 3.5, 3.11 and 3.15). */
static void join_and_work(void)
{
	uint8_t sid;

	include();
	s2_bootstrap_keys(KEY_AUTH);
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_S2_AUTH,
		    "zwave_s2_highest() is not ZWAVE_SEC_S2_AUTH");
	TEST_ASSERT(node_id() == NODE_LR, "node_id() is not NODE_LR");

	/* Commands work with the key only. */
	CTL_SEND(0x25, 0x01, 0xFF);
	TEST_ASSERT(switch_state == -1, "switch_state is %lld, not -1", (long long)(switch_state));
	CS_SEND(ZWAVE_SEC_S2_AUTH, 0x25, 0x01, 0xFF);
	TEST_ASSERT(switch_state == 1, "switch_state is %lld, not 1", (long long)(switch_state));
	CS_SEND(ZWAVE_SEC_S2_AUTH, 0x25, 0x02);
	CS_EXPECT(ZWAVE_SEC_S2_AUTH, 0x25, 0x03, 0xFF, 0xFF, 0x00);

	/* The Lifeline hears a local change. */
	CS_SEND(ZWAVE_SEC_S2_AUTH, 0x85, 0x01, 0x01, CTL);
	ctl.log_len = 0;
	zwave_app_switch_update(false);
	k_sleep(SETTLE);
	sid = CS_EXPECT_SUPERVISED(ZWAVE_SEC_S2_AUTH, 0x25, 0x03, 0x00, 0x00, 0x00);
	CS_SEND(ZWAVE_SEC_S2_AUTH, 0x6C, 0x02, sid, 0xFF, 0x00);
}

static void test_lr_smart_start(void)
{
	TEST_START("lr_smart_start");
	before();

	join_and_work();

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_smart_start");
}

/** The controller is on the other channel of Long Range. */
static void test_lr_smart_start_channel_b(void)
{
	TEST_START("lr_smart_start_channel_b");
	before();

	peer_region(&ctl, ZWAVE_RADIO_REGION_US_LR_B);
	join_and_work();

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_smart_start_channel_b");
}

/** The same on the European channels. */
static void test_lr_smart_start_eu(void)
{
	int err;
	TEST_START("lr_smart_start_eu");
	before();

	peer_region(&ctl, ZWAVE_RADIO_REGION_EU_LR_A);
	peer_region(&other, ZWAVE_RADIO_REGION_EU_LR);
	err = zwave_mac_stop(&zwave_app_nwk()->mac);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	err = zwave_mac_set_region(&zwave_app_nwk()->mac, ZWAVE_RADIO_REGION_EU);
	TEST_ASSERT(err == 0, "zwave_mac_set_region failed (err %d)", err);
	err = zwave_app_start(HOME_ID, NODE_LR);
	TEST_ASSERT(err == 0, "zwave_app_start failed (err %d)", err);
	join_and_work();

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_smart_start_eu");
}

/** A node that sleeps joins, then hears a frame only after a beam (5008 clause 3.18). */
static void test_lr_fl_node(void)
{
	int err;
	TEST_START("lr_fl_node");
	before();

	const struct logged *l;

	fl_info = info;
	fl_info.fl_interval_ms = ZWAVE_MAC_FL_1000MS;
	err = zwave_mac_stop(&zwave_app_nwk()->mac);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	k_sleep(SETTLE);
	err = zwave_app_init(radio_b, &fl_info, &cb);
	TEST_ASSERT(err == 0, "zwave_app_init failed (err %d)", err);
	err = zwave_mac_set_region(&zwave_app_nwk()->mac, ZWAVE_RADIO_REGION_US);
	TEST_ASSERT(err == 0, "zwave_mac_set_region failed (err %d)", err);
	err = zwave_app_start(0, 0);
	TEST_ASSERT(err == 0, "zwave_app_start failed (err %d)", err);

	include();
	s2_bootstrap_keys(KEY_AUTH);
	k_sleep(K_SECONDS(10));
	TEST_ASSERT(!answers(), "does not sleep");

	wake_up_ms = ZWAVE_MAC_FL_1000MS;
	TEST_ASSERT(answers(), "missed the beam");
	CTL_SEND(CC_LR, LR_REQUEST_NIF);
	l = find(&ctl, (const uint8_t[]){CC_LR, LR_NIF}, 2);
	TEST_ASSERT(l != NULL, "l is NULL");
	/* Not listening, Sensor 1000 ms. */
	TEST_ASSERT(l->data[2] == 0x00, "l->data[2] is %lld, not 0x00", (long long)(l->data[2]));
	TEST_ASSERT(l->data[3] == 0x40, "l->data[3] is %lld, not 0x40", (long long)(l->data[3]));

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_fl_node");
}

/** The network, the keys and the channels survive a reboot; the node tells it once (5008 3.7). */
static void test_lr_reboot(void)
{
	int err;
	TEST_START("lr_reboot");
	before();

	uint8_t included[6] = {CC_LR, LR_INCLUDED};

	include();
	s2_bootstrap_keys(KEY_AUTH);
	boot_node();
	TEST_ASSERT(node_id() == NODE_LR, "node_id() is not NODE_LR");
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_S2_AUTH,
		    "zwave_s2_highest() is not ZWAVE_SEC_S2_AUTH");

	other.log_len = 0;
	err = zwave_app_smart_start();
	TEST_ASSERT(err == 0, "zwave_app_smart_start failed (err %d)", err);
	k_sleep(K_SECONDS(20));
	sys_put_be32(nwi_home_id(), &included[2]);
	/* One frame, on each of the channels. */
	TEST_ASSERT(other.log_len == LR_CHANNELS, "other.log_len is %lld, not LR_CHANNELS",
		    (long long)(other.log_len));
	for (uint8_t ch = 0; ch < LR_CHANNELS; ch++) {
		const struct logged *l = heard(LR_INCLUDED, ch, 0);

		TEST_ASSERT(l != NULL, "l is NULL");
		TEST_ASSERT(l->home_id == HOME_ID, "l->home_id is %lld, not HOME_ID",
			    (long long)(l->home_id));
		TEST_ASSERT(l->src == NODE_LR, "l->src is %lld, not NODE_LR", (long long)(l->src));
		TEST_ASSERT(l->dst == ZWAVE_NODE_ID_LR_BROADCAST,
			    "l->dst is %lld, not ZWAVE_NODE_ID_LR_BROADCAST", (long long)(l->dst));
		TEST_ASSERT(l->len == sizeof(included), "l->len is %lld, not sizeof(included)",
			    (long long)(l->len));
		TEST_ASSERT(memcmp(l->data, included, sizeof(included)) == 0,
			    "l->data differs from included");
	}

	cs.span_sec = ZWAVE_SEC_NONE;
	CS_SEND(ZWAVE_SEC_S2_AUTH, 0x25, 0x01, 0xFF);
	TEST_ASSERT(switch_state == 1, "switch_state is %lld, not 1", (long long)(switch_state));

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_reboot");
}

/** A node that restarts before it has a key is in no network (5006 clause 6.5.4.1.4). */
static void test_lr_reboot_without_key(void)
{
	TEST_START("lr_reboot_without_key");
	before();

	include();
	TEST_ASSERT(node_id() == NODE_LR, "node_id() is not NODE_LR");
	boot_node();
	TEST_ASSERT(node_id() == 0, "node_id() is not 0");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_reboot_without_key");
}

/** What an older firmware stored, with a NodeID of one byte, is still a network. */
static void test_lr_stored_before_lr(void)
{
	int err;
	TEST_START("lr_stored_before_lr");
	before();

	uint8_t old[5];

	sys_put_le32(HOME_ID, old);
	old[4] = DUT;
	err = settings_save_one("zwave/id", old, sizeof(old));
	TEST_ASSERT(err == 0, "settings_save_one failed (err %d)", err);
	boot_node();
	TEST_ASSERT(zwave_nwk_home_id(zwave_app_nwk()) == HOME_ID,
		    "zwave_nwk_home_id(zwave_app_nwk()) is not HOME_ID");
	TEST_ASSERT(node_id() == DUT, "node_id() is not DUT");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_stored_before_lr");
}

/** Without a key that needs authentication the inclusion failed (5006 clause 6.5.4.1.4). */
static void test_lr_no_key(void)
{
	TEST_START("lr_no_key");
	before();

	include();
	other.log_len = 0;
	s2_bootstrap_keys(0x00);
	check_left();

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_no_key");
}

/** S2 Unauthenticated is not requested, nor accepted (5046 clause 7.2.9.1). */
static void test_lr_key_unauthenticated(void)
{
	TEST_START("lr_key_unauthenticated");
	before();

	include();
	CTL_SEND(0x9F, 0x04);
	EXPECT(&ctl, 0x9F, 0x05, 0x04, 0x02, 0x01, KEY_AUTH);
	other.log_len = 0;
	CTL_SEND(0x9F, 0x06, 0x00, 0x02, 0x01, KEY_UNAUTH | KEY_AUTH);
	EXPECT(&ctl, 0x9F, 0x07, 0x01);
	check_left();

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_key_unauthenticated");
}

/** S2 bootstrapping that does not start: the node leaves (5006 clause 6.5.4.1.4). */
static void test_lr_no_bootstrapping(void)
{
	TEST_START("lr_no_bootstrapping");
	before();

	include();
	other.log_len = 0;
	k_sleep(K_SECONDS(35));
	check_left();

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_no_bootstrapping");
}

/** At most 10 s between the commands of an inclusion (5008 clause 3.12). */
static void test_lr_step_timeout(void)
{
	TEST_START("lr_step_timeout");
	before();

	request_inclusion();
	assign();
	k_sleep(K_MSEC(STEP_TIMEOUT_MS - 1000));
	/* It counts from the last one. */
	TEST_ASSERT(answers(), "answers() is false");
	k_sleep(K_MSEC(STEP_TIMEOUT_MS - 1000));
	TEST_ASSERT(node_id() == NODE_LR, "node_id() is not NODE_LR");
	other.log_len = 0;
	k_sleep(K_MSEC(1000));
	check_left();

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_step_timeout");
}

/** Assign IDs that a node must not take (5008 clauses 3.5 and 3.19). */
static void test_lr_assign_ids_refused(void)
{
	int err;
	TEST_START("lr_assign_ids_refused");
	before();

	static const uint16_t bad[] = {0, DUT, ZWAVE_NODE_ID_LR_MIN - 1, ZWAVE_NODE_ID_LR_MAX + 1};
	uint32_t auth;

	/* A node in a network takes no other, but acknowledges the command. */
	TEST_ASSERT(send_ids(LR_ASSIGN_IDS, 0, NODE_LR, true, NODE_LR + 1, FOREIGN_HOME_ID) == 0,
		    "send_ids(...) is not 0");
	TEST_ASSERT(node_id() == NODE_LR, "node_id() is not NODE_LR");

	/* Not before it asked. */
	err = zwave_app_reset_locally();
	TEST_ASSERT(err == 0, "zwave_app_reset_locally failed (err %d)", err);
	auth = auth_home_id();
	err = zwave_app_smart_start();
	TEST_ASSERT(err == 0, "zwave_app_smart_start failed (err %d)", err);
	k_sleep(SETTLE);
	TEST_ASSERT(send_ids(LR_ASSIGN_IDS, auth, 0, true, NODE_LR, HOME_ID) == 0,
		    "send_ids(LR_ASSIGN_IDS, auth, 0, true, NODE_LR, HOME_ID) is not 0");
	TEST_ASSERT(node_id() == 0, "node_id() is not 0");

	k_sleep(K_MSEC(REQUEST_MS));
	(void)send_ids(LR_ASSIGN_IDS, auth, ZWAVE_NODE_ID_LR_BROADCAST, false, NODE_LR, HOME_ID);
	TEST_ASSERT(node_id() == 0, "taken from a broadcast");
	(void)send_ids(LR_ASSIGN_IDS, HOME_ID, 0, false, NODE_LR, HOME_ID);
	TEST_ASSERT(node_id() == 0, "taken on another HomeID");
	ARRAY_FOR_EACH(bad, i) {
		(void)send_ids(LR_ASSIGN_IDS, auth, 0, false, bad[i], HOME_ID);
		TEST_ASSERT(node_id() == 0, "took NodeID %u", bad[i]);
	}
	assign();

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_assign_ids_refused");
}

/** The node asks to leave and is confirmed (5008 clauses 3.6, 3.10 and 3.16). */
static void test_lr_exclude(void)
{
	int err;
	TEST_START("lr_exclude");
	before();

	const struct logged *l;

	/* As at power up. */
	err = zwave_app_smart_start();
	TEST_ASSERT(err == 0, "zwave_app_smart_start failed (err %d)", err);
	other.log_len = 0;
	err = zwave_app_learn_mode(true);
	TEST_ASSERT(err == 0, "zwave_app_learn_mode failed (err %d)", err);
	k_sleep(SETTLE);
	l = heard(LR_EXCLUDE, 0, 0);
	TEST_ASSERT(l != NULL, "l is NULL");
	TEST_ASSERT(heard(LR_EXCLUDE, 1, 0) != NULL, "heard(LR_EXCLUDE, 1, 0) is NULL");
	TEST_ASSERT(l->home_id == HOME_ID, "l->home_id is %lld, not HOME_ID",
		    (long long)(l->home_id));
	TEST_ASSERT(l->src == NODE_LR, "l->src is %lld, not NODE_LR", (long long)(l->src));
	TEST_ASSERT(l->dst == ZWAVE_NODE_ID_LR_BROADCAST,
		    "l->dst is %lld, not ZWAVE_NODE_ID_LR_BROADCAST", (long long)(l->dst));
	check_info(l, 0x00);

	/* Another node's, or another network's, is not for this one. */
	TEST_ASSERT(send_ids(LR_CONFIRM, 0, NODE_LR, true, NODE_LR + 1, HOME_ID) == 0,
		    "send_ids(LR_CONFIRM, 0, NODE_LR, true, NODE_LR + 1, HOME_ID) is not 0");
	TEST_ASSERT(send_ids(LR_CONFIRM, 0, NODE_LR, true, NODE_LR, FOREIGN_HOME_ID) == 0,
		    "send_ids(...) is not 0");
	TEST_ASSERT(node_id() == NODE_LR, "node_id() is not NODE_LR");

	TEST_ASSERT(send_ids(LR_CONFIRM, 0, NODE_LR, true, NODE_LR, HOME_ID) == 0,
		    "not acknowledged");
	TEST_ASSERT(node_id() == 0, "node_id() is not 0");
	TEST_ASSERT(zwave_nwk_home_id(zwave_app_nwk()) == nwi_home_id(),
		    "zwave_nwk_home_id(zwave_app_nwk()) is not nwi_home_id()");
	TEST_ASSERT(!answers(), "answers is true");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_exclude");
}

/** The controller of another network excludes the node, 2 s after it asked (5008 clause 3.17). */
static void test_lr_exclude_foreign(void)
{
	int err;
	TEST_START("lr_exclude_foreign");
	before();

	err = zwave_app_learn_mode(true);
	TEST_ASSERT(err == 0, "zwave_app_learn_mode failed (err %d)", err);
	k_sleep(K_MSEC(1900));
	(void)send_ids(LR_CONFIRM, FOREIGN_HOME_ID, NODE_LR, false, NODE_LR, HOME_ID);
	TEST_ASSERT(node_id() == 0, "node_id() is not 0");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_exclude_foreign");
}

/** Only a node that asked can be excluded (5006 clause 6.3.1.9.3). */
static void test_lr_exclude_unasked(void)
{
	TEST_START("lr_exclude_unasked");
	before();

	TEST_ASSERT(send_ids(LR_CONFIRM, 0, NODE_LR, true, NODE_LR, HOME_ID) == 0,
		    "send_ids(LR_CONFIRM, 0, NODE_LR, true, NODE_LR, HOME_ID) is not 0");
	TEST_ASSERT(node_id() == NODE_LR, "node_id() is not NODE_LR");
	(void)send_ids(LR_CONFIRM, FOREIGN_HOME_ID, NODE_LR, false, NODE_LR, HOME_ID);
	TEST_ASSERT(node_id() == NODE_LR, "node_id() is not NODE_LR");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_exclude_unasked");
}

/** A node resets itself: the Lifeline hears it, over Long Range too (5046 clause 3.2.18). */
static void test_lr_reset_locally(void)
{
	int err;
	TEST_START("lr_reset_locally");
	before();

	CTL_SEND(0x85, 0x01, 0x01, CTL);
	ctl.log_len = 0;
	err = zwave_app_reset_locally();
	TEST_ASSERT(err == 0, "zwave_app_reset_locally failed (err %d)", err);
	k_sleep(SETTLE);
	EXPECT(&ctl, 0x5A, 0x01);
	TEST_ASSERT(node_id() == 0, "node_id() is not 0");
	TEST_ASSERT(!answers(), "answers is true");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_reset_locally");
}

/** Long Range is direct range only: no routes, no Explore Frame (5008 clause 3.13). */
static void test_lr_direct_only(void)
{
	int err;
	TEST_START("lr_direct_only");
	before();

	static const uint8_t report[] = {0x25, 0x03, 0xFF};

	err = zwave_mac_stop(&ctl.mac);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	other.log_len = 0;
	err = zwave_nwk_send(zwave_app_nwk(), CTL, report, sizeof(report));
	TEST_ASSERT(err == -ETIMEDOUT, "zwave_nwk_send returned %d, not -ETIMEDOUT", err);
	k_sleep(SETTLE);
	TEST_ASSERT(other.log_len == TRANSMISSIONS, "other.log_len is %lld, not TRANSMISSIONS",
		    (long long)(other.log_len));
	for (size_t i = 0; i < other.log_len; i++) {
		TEST_ASSERT(other.log[i].len == sizeof(report),
			    "other.log[i].len is %lld, not sizeof(report)",
			    (long long)(other.log[i].len));
		TEST_ASSERT(memcmp(other.log[i].data, report, sizeof(report)) == 0,
			    "other.log[i].data differs from report");
		TEST_ASSERT(other.log[i].ack_req, "other.log[i].ack_req is false");
	}
	err = zwave_mac_start(&ctl.mac);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_direct_only");
}

/** A node included as a classic one is that only (5008 clause 3.18). */
static void test_lr_classic_only(void)
{
	int err;
	TEST_START("lr_classic_only");
	before();

	uint8_t ids[7] = {0x01, 0x03, DUT};
	const struct zwave_mac_tx tx = {
		.home_id = auth_home_id(),
		.seq = 1,
		.ack_req = true,
		.channel = 1,
		.rate = ZWAVE_RADIO_RATE_R2,
		.payload = ids,
		.payload_len = sizeof(ids),
	};

	request_inclusion();
	/* The classic Inclusion Request. */
	k_sleep(K_SECONDS(2));
	sys_put_be32(HOME_ID, &ids[3]);
	err = zwave_mac_send(&ctl.mac, &tx);
	TEST_ASSERT(err == 0, "zwave_mac_send failed (err %d)", err);
	k_sleep(SETTLE);
	TEST_ASSERT(node_id() == DUT, "node_id() is not DUT");

	/* It neither hears Long Range nor sends there. */
	other.log_len = 0;
	TEST_ASSERT(ctl_send_on(HOME_ID, DUT, true, (const uint8_t[]){0x00}, 1) != 0,
		    "ctl_send_on(HOME_ID, DUT, true, (const uint8_t[]){0x00}, 1) is but must "
		    "differ from 0");
	on_lr = false;
	dut = DUT;
	CTL_SEND(0x01, 0x02);
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x01, 0x01}, 2) != NULL,
		    "find(&ctl, (const uint8_t[]){0x01, 0x01}, 2) is NULL");
	ARRAY_FOR_EACH(other.log, i) {
		TEST_ASSERT(!(i < other.log_len && other.log[i].src == DUT),
			    "i < other.log_len && other.log[i].src == DUT is true");
	}

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_classic_only");
}

/** Network commands may come encrypted; the answer then is too (5046 clause 4.2.7.5). */
static void test_lr_node_info_secure(void)
{
	int err;
	TEST_START("lr_node_info_secure");
	before();

	uint8_t pt[ZWAVE_RADIO_MAX_FRAME_SIZE];

	include();
	s2_bootstrap_keys(KEY_AUTH);
	CS_SEND(ZWAVE_SEC_S2_AUTH, CC_LR, LR_REQUEST_NIF);
	TEST_ASSERT(cs_decrypt(ZWAVE_SEC_S2_AUTH, pt) > 8,
		    "cs_decrypt(ZWAVE_SEC_S2_AUTH, pt) is not above 8");
	TEST_ASSERT(pt[0] == CC_LR, "pt[0] is %lld, not CC_LR", (long long)(pt[0]));
	TEST_ASSERT(pt[1] == LR_NIF, "pt[1] is %lld, not LR_NIF", (long long)(pt[1]));
	/* The others may not. */
	err = zwave_app_learn_mode(true);
	TEST_ASSERT(err == 0, "zwave_app_learn_mode failed (err %d)", err);
	k_sleep(SETTLE);
	CS_SEND(ZWAVE_SEC_S2_AUTH, CC_LR, LR_CONFIRM, NODE_LR >> 8, NODE_LR & 0xFF, 0xC0, 0xFF,
		0xEE, 0x01);
	TEST_ASSERT(node_id() == NODE_LR, "node_id() is not NODE_LR");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lr_node_info_secure");
}

static const struct bst_test_instance lr_tests[] = {
	{.test_id = "lr_nop", .test_main_f = test_lr_nop},
	{.test_id = "lr_node_info", .test_main_f = test_lr_node_info},
	{.test_id = "lr_smart_start_requests", .test_main_f = test_lr_smart_start_requests},
	{.test_id = "lr_smart_start", .test_main_f = test_lr_smart_start},
	{.test_id = "lr_smart_start_channel_b", .test_main_f = test_lr_smart_start_channel_b},
	{.test_id = "lr_smart_start_eu", .test_main_f = test_lr_smart_start_eu},
	{.test_id = "lr_fl_node", .test_main_f = test_lr_fl_node},
	{.test_id = "lr_reboot", .test_main_f = test_lr_reboot},
	{.test_id = "lr_reboot_without_key", .test_main_f = test_lr_reboot_without_key},
	{.test_id = "lr_stored_before_lr", .test_main_f = test_lr_stored_before_lr},
	{.test_id = "lr_no_key", .test_main_f = test_lr_no_key},
	{.test_id = "lr_key_unauthenticated", .test_main_f = test_lr_key_unauthenticated},
	{.test_id = "lr_no_bootstrapping", .test_main_f = test_lr_no_bootstrapping},
	{.test_id = "lr_step_timeout", .test_main_f = test_lr_step_timeout},
	{.test_id = "lr_assign_ids_refused", .test_main_f = test_lr_assign_ids_refused},
	{.test_id = "lr_exclude", .test_main_f = test_lr_exclude},
	{.test_id = "lr_exclude_foreign", .test_main_f = test_lr_exclude_foreign},
	{.test_id = "lr_exclude_unasked", .test_main_f = test_lr_exclude_unasked},
	{.test_id = "lr_reset_locally", .test_main_f = test_lr_reset_locally},
	{.test_id = "lr_direct_only", .test_main_f = test_lr_direct_only},
	{.test_id = "lr_classic_only", .test_main_f = test_lr_classic_only},
	{.test_id = "lr_node_info_secure", .test_main_f = test_lr_node_info_secure},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_lr_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, lr_tests);
}
