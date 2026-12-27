/*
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
#include <zephyr/ztest.h>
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

/** Put a scripted node on a frequency plan. */
static void peer_region(struct peer *p, enum zwave_radio_region region)
{
	zassert_ok(zwave_mac_stop(&p->mac));
	zassert_ok(zwave_mac_set_region(&p->mac, region));
	zassert_ok(zwave_mac_start(&p->mac));
}

/** Boot the node under test on the US plan, with what it stored. */
static void boot_node(void)
{
	zassert_ok(zwave_mac_stop(&zwave_app_nwk()->mac));
	k_sleep(SETTLE);
	zassert_ok(zwave_app_init(radio_b, &info, &cb));
	zassert_ok(zwave_mac_set_region(&zwave_app_nwk()->mac, ZWAVE_RADIO_REGION_US));
	zassert_ok(settings_load());
	zassert_ok(zwave_app_resume());
}

/** A controller, a recorder and the node under test, in the network of Long Range. */
static void before(void *fixture)
{
	ARG_UNUSED(fixture);

	harness_start(&info, &cb);
	peer_region(&ctl, ZWAVE_RADIO_REGION_US_LR_A);
	peer_region(&other, ZWAVE_RADIO_REGION_US_LR);
	zwave_mac_set_promiscuous(&other.mac, true);
	zassert_ok(zwave_mac_stop(&zwave_app_nwk()->mac));
	zassert_ok(zwave_mac_set_region(&zwave_app_nwk()->mac, ZWAVE_RADIO_REGION_US));
	zassert_ok(zwave_app_start(HOME_ID, NODE_LR));
	switch_state = -1;
	on_lr = true;
	requested = KEY_AUTH;
	dut = NODE_LR;
	wake_up_ms = 0;
}

ZTEST_SUITE(zwave_lr, NULL, NULL, before, harness_stop, NULL);

/** NWI or Auth HomeID from DSK bytes (5006 Figures 4.11 and 4.12). */
static uint32_t home_id_of(const uint8_t *p)
{
	return (sys_get_be32(p) | 0xC0000000U) & ~1U;
}

/** HomeID the node asks on. */
static uint32_t nwi_home_id(void)
{
	uint8_t dsk[ZWAVE_DSK_LEN];

	zassert_ok(zwave_app_dsk(dsk));

	return home_id_of(&dsk[8]);
}

/** HomeID the answer comes on. */
static uint32_t auth_home_id(void)
{
	uint8_t dsk[ZWAVE_DSK_LEN];

	zassert_ok(zwave_app_dsk(dsk));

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
	static const uint8_t nop[] = {0x00};

	return ctl_send_on(0, NODE_LR, true, nop, sizeof(nop)) == 0;
}

/** Leave the network, ask for SmartStart and wait for the Inclusion Request in Long Range. */
static void request_inclusion(void)
{
	zassert_ok(zwave_app_reset_locally());
	other.log_len = 0;
	zassert_ok(zwave_app_smart_start());
	k_sleep(K_MSEC(REQUEST_MS));
	k_sleep(SETTLE);
	zassert_not_null(heard(LR_INCLUDE, 0, 0), "no Inclusion Request");
}

/** Give the node its NodeID. */
static void assign(void)
{
	zassert_ok(send_ids(LR_ASSIGN_IDS, auth_home_id(), 0, true, NODE_LR, HOME_ID));
	zassert_equal(node_id(), NODE_LR);
	zassert_equal(zwave_nwk_home_id(zwave_app_nwk()), HOME_ID);
}

/** An inclusion up to S2 bootstrapping (5006 Figure 6.5). */
static void include(void)
{
	request_inclusion();
	assign();
	zassert_true(answers());
	CTL_SEND(CC_LR, LR_COMPLETE);
}

/** The node is in no network and asks for one again. */
static void check_left(void)
{
	k_sleep(SETTLE);
	zassert_equal(node_id(), 0, "still included");
	zassert_not_null(heard(LR_PRIME, 0, 0), "not back in SmartStart");
	zassert_false(answers());
}

/** No Operation is acknowledged (5008 clause 3.2). */
ZTEST(zwave_lr, test_nop)
{
	zassert_true(answers());
}

/** Check what follows the Command in a Node Information Frame. */
static void check_info(const struct logged *l, uint8_t capabilities)
{
	const uint8_t *p = &l->data[2];

	/* Always listening. */
	zassert_equal(*p++, 0x80);
	zassert_equal(*p++, capabilities);
	/* 100 kbit/s (5006 Table 6.5). */
	zassert_equal(*p++, 0x02);
	zassert_equal(*p++, GENERIC_SWITCH);
	zassert_equal(*p++, 0x00);
	zassert_equal(*p, l->len - (p + 1 - l->data), "Command Class List Length");
	zassert_not_null(memchr(p + 1, 0x9F, *p), "no Security 2");
	for (uint8_t i = 1; i <= *p; i++) {
		zassert_true(p[i] > 0x20);
	}
}

/** The answer to Request Node Information Frame, but not to a broadcast (5008 3.3 and 3.4). */
ZTEST(zwave_lr, test_node_info)
{
	static const uint8_t request[] = {CC_LR, LR_REQUEST_NIF};
	const struct logged *l;

	CTL_SEND(CC_LR, LR_REQUEST_NIF);
	l = find(&ctl, (const uint8_t[]){CC_LR, LR_NIF}, 2);
	zassert_not_null(l);
	zassert_equal(l->dst, CTL);
	zassert_equal(l->home_id, HOME_ID);
	check_info(l, 0x00);

	send_from(&ctl, ZWAVE_NODE_ID_LR_BROADCAST, request, sizeof(request));
	EXPECT_NONE(&ctl, CC_LR);

	/* The commands of classic Z-Wave do nothing here. */
	CTL_SEND(0x01, 0x02);
	EXPECT_NONE(&ctl, 0x01);
}

/** The first two requests in both networks, and when they come (5008 3.8, 3.9, 3.12 and 3.18). */
ZTEST(zwave_lr, test_smart_start_requests)
{
	int64_t prime = 0, request = 0;
	size_t classic = 0;

	zassert_ok(zwave_app_reset_locally());
	zwave_mac_set_promiscuous(&ctl.mac, true);
	ctl.log_len = 0;
	other.log_len = 0;
	zassert_ok(zwave_app_smart_start());
	k_sleep(K_MSEC(2 * (REQUEST_MS + REQUEST_VARY_MS) + SECOND_MAX_MS));

	for (uint8_t ch = 0; ch < LR_CHANNELS; ch++) {
		const struct logged *p1 = heard(LR_PRIME, ch, 0);
		const struct logged *r1 = heard(LR_INCLUDE, ch, 0);
		const struct logged *p2 = heard(LR_PRIME, ch, 1);

		zassert_true(p1 != NULL && r1 != NULL && p2 != NULL);
		zassert_equal(p1->home_id, nwi_home_id());
		zassert_equal(r1->home_id, nwi_home_id());
		zassert_equal(p1->src, 0);
		zassert_equal(p1->dst, ZWAVE_NODE_ID_LR_BROADCAST);
		zassert_equal(r1->dst, ZWAVE_NODE_ID_LR_BROADCAST);
		zassert_false(p1->ack_req);
		check_info(p1, 0x10);
		check_info(r1, 0x10);
		zassert_within(r1->time - p1->time, REQUEST_MS, REQUEST_VARY_MS);
		zassert_true(p2->time - r1->time <= SECOND_MAX_MS);
	}

	/* The classic ones come in Explore Frames. */
	for (size_t i = 0; i < ctl.log_len; i++) {
		const struct logged *l = &ctl.log[i];

		if (l->rate == ZWAVE_RADIO_RATE_LR1 || l->len < 14 || l->data[12] != 0x01) {
			continue;
		}
		zassert_equal(l->home_id, nwi_home_id());
		if (classic == 0) {
			zassert_equal(l->data[13], 0x27);
			prime = l->time;
		} else if (classic == 1) {
			zassert_equal(l->data[13], 0x28);
			request = l->time;
			zassert_within(request - prime, REQUEST_MS, REQUEST_VARY_MS);
		} else if (classic == 2) {
			zassert_equal(l->data[13], 0x27);
			zassert_true(l->time - request <= SECOND_MAX_MS);
		}
		classic++;
	}
	zassert_true(classic >= 3, "only %zu classic requests", classic);
}

/** Join with S2 Authenticated, then work as a light (5008 3.5, 3.11 and 3.15). */
static void join_and_work(void)
{
	uint8_t sid;

	include();
	s2_bootstrap_keys(KEY_AUTH);
	zassert_equal(zwave_s2_highest(), ZWAVE_SEC_S2_AUTH);
	zassert_equal(node_id(), NODE_LR);

	/* Commands work with the key only. */
	CTL_SEND(0x25, 0x01, 0xFF);
	zassert_equal(switch_state, -1);
	CS_SEND(ZWAVE_SEC_S2_AUTH, 0x25, 0x01, 0xFF);
	zassert_equal(switch_state, 1);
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

ZTEST(zwave_lr, test_smart_start)
{
	join_and_work();
}

/** The controller is on the other channel of Long Range. */
ZTEST(zwave_lr, test_smart_start_channel_b)
{
	peer_region(&ctl, ZWAVE_RADIO_REGION_US_LR_B);
	join_and_work();
}

/** The same on the European channels. */
ZTEST(zwave_lr, test_smart_start_eu)
{
	peer_region(&ctl, ZWAVE_RADIO_REGION_EU_LR_A);
	peer_region(&other, ZWAVE_RADIO_REGION_EU_LR);
	zassert_ok(zwave_mac_stop(&zwave_app_nwk()->mac));
	zassert_ok(zwave_mac_set_region(&zwave_app_nwk()->mac, ZWAVE_RADIO_REGION_EU));
	zassert_ok(zwave_app_start(HOME_ID, NODE_LR));
	join_and_work();
}

/** A node that sleeps joins, then hears a frame only after a beam (5008 clause 3.18). */
ZTEST(zwave_lr, test_fl_node)
{
	const struct logged *l;

	fl_info = info;
	fl_info.fl_interval_ms = ZWAVE_MAC_FL_1000MS;
	zassert_ok(zwave_mac_stop(&zwave_app_nwk()->mac));
	k_sleep(SETTLE);
	zassert_ok(zwave_app_init(radio_b, &fl_info, &cb));
	zassert_ok(zwave_mac_set_region(&zwave_app_nwk()->mac, ZWAVE_RADIO_REGION_US));
	zassert_ok(zwave_app_start(0, 0));

	include();
	s2_bootstrap_keys(KEY_AUTH);
	k_sleep(K_SECONDS(10));
	zassert_false(answers(), "does not sleep");

	wake_up_ms = ZWAVE_MAC_FL_1000MS;
	zassert_true(answers(), "missed the beam");
	CTL_SEND(CC_LR, LR_REQUEST_NIF);
	l = find(&ctl, (const uint8_t[]){CC_LR, LR_NIF}, 2);
	zassert_not_null(l);
	/* Not listening, Sensor 1000 ms. */
	zassert_equal(l->data[2], 0x00);
	zassert_equal(l->data[3], 0x40);
}

/** The network, the keys and the channels survive a reboot; the node tells it once (5008 3.7). */
ZTEST(zwave_lr, test_reboot)
{
	uint8_t included[6] = {CC_LR, LR_INCLUDED};

	include();
	s2_bootstrap_keys(KEY_AUTH);
	boot_node();
	zassert_equal(node_id(), NODE_LR);
	zassert_equal(zwave_s2_highest(), ZWAVE_SEC_S2_AUTH);

	other.log_len = 0;
	zassert_ok(zwave_app_smart_start());
	k_sleep(K_SECONDS(20));
	sys_put_be32(nwi_home_id(), &included[2]);
	/* One frame, on each of the channels. */
	zassert_equal(other.log_len, LR_CHANNELS);
	for (uint8_t ch = 0; ch < LR_CHANNELS; ch++) {
		const struct logged *l = heard(LR_INCLUDED, ch, 0);

		zassert_not_null(l);
		zassert_equal(l->home_id, HOME_ID);
		zassert_equal(l->src, NODE_LR);
		zassert_equal(l->dst, ZWAVE_NODE_ID_LR_BROADCAST);
		zassert_equal(l->len, sizeof(included));
		zassert_mem_equal(l->data, included, sizeof(included));
	}

	cs.span_sec = ZWAVE_SEC_NONE;
	CS_SEND(ZWAVE_SEC_S2_AUTH, 0x25, 0x01, 0xFF);
	zassert_equal(switch_state, 1);
}

/** A node that restarts before it has a key is in no network (5006 clause 6.5.4.1.4). */
ZTEST(zwave_lr, test_reboot_without_key)
{
	include();
	zassert_equal(node_id(), NODE_LR);
	boot_node();
	zassert_equal(node_id(), 0);
}

/** What an older firmware stored, with a NodeID of one byte, is still a network. */
ZTEST(zwave_lr, test_stored_before_lr)
{
	uint8_t old[5];

	sys_put_le32(HOME_ID, old);
	old[4] = DUT;
	zassert_ok(settings_save_one("zwave/id", old, sizeof(old)));
	boot_node();
	zassert_equal(zwave_nwk_home_id(zwave_app_nwk()), HOME_ID);
	zassert_equal(node_id(), DUT);
}

/** Without a key that needs authentication the inclusion failed (5006 clause 6.5.4.1.4). */
ZTEST(zwave_lr, test_no_key)
{
	include();
	other.log_len = 0;
	s2_bootstrap_keys(0x00);
	check_left();
}

/** S2 Unauthenticated is not requested, nor accepted (5046 clause 7.2.9.1). */
ZTEST(zwave_lr, test_key_unauthenticated)
{
	include();
	CTL_SEND(0x9F, 0x04);
	EXPECT(&ctl, 0x9F, 0x05, 0x04, 0x02, 0x01, KEY_AUTH);
	other.log_len = 0;
	CTL_SEND(0x9F, 0x06, 0x00, 0x02, 0x01, KEY_UNAUTH | KEY_AUTH);
	EXPECT(&ctl, 0x9F, 0x07, 0x01);
	check_left();
}

/** S2 bootstrapping that does not start: the node leaves (5006 clause 6.5.4.1.4). */
ZTEST(zwave_lr, test_no_bootstrapping)
{
	include();
	other.log_len = 0;
	k_sleep(K_SECONDS(35));
	check_left();
}

/** At most 10 s between the commands of an inclusion (5008 clause 3.12). */
ZTEST(zwave_lr, test_step_timeout)
{
	request_inclusion();
	assign();
	k_sleep(K_MSEC(STEP_TIMEOUT_MS - 1000));
	/* It counts from the last one. */
	zassert_true(answers());
	k_sleep(K_MSEC(STEP_TIMEOUT_MS - 1000));
	zassert_equal(node_id(), NODE_LR);
	other.log_len = 0;
	k_sleep(K_MSEC(1000));
	check_left();
}

/** Assign IDs that a node must not take (5008 clauses 3.5 and 3.19). */
ZTEST(zwave_lr, test_assign_ids_refused)
{
	static const uint16_t bad[] = {0, DUT, ZWAVE_NODE_ID_LR_MIN - 1, ZWAVE_NODE_ID_LR_MAX + 1};
	uint32_t auth;

	/* A node in a network takes no other, but acknowledges the command. */
	zassert_ok(send_ids(LR_ASSIGN_IDS, 0, NODE_LR, true, NODE_LR + 1, FOREIGN_HOME_ID));
	zassert_equal(node_id(), NODE_LR);

	/* Not before it asked. */
	zassert_ok(zwave_app_reset_locally());
	auth = auth_home_id();
	zassert_ok(zwave_app_smart_start());
	k_sleep(SETTLE);
	zassert_ok(send_ids(LR_ASSIGN_IDS, auth, 0, true, NODE_LR, HOME_ID));
	zassert_equal(node_id(), 0);

	k_sleep(K_MSEC(REQUEST_MS));
	(void)send_ids(LR_ASSIGN_IDS, auth, ZWAVE_NODE_ID_LR_BROADCAST, false, NODE_LR, HOME_ID);
	zassert_equal(node_id(), 0, "taken from a broadcast");
	(void)send_ids(LR_ASSIGN_IDS, HOME_ID, 0, false, NODE_LR, HOME_ID);
	zassert_equal(node_id(), 0, "taken on another HomeID");
	ARRAY_FOR_EACH(bad, i) {
		(void)send_ids(LR_ASSIGN_IDS, auth, 0, false, bad[i], HOME_ID);
		zassert_equal(node_id(), 0, "took NodeID %u", bad[i]);
	}
	assign();
}

/** The node asks to leave and is confirmed (5008 clauses 3.6, 3.10 and 3.16). */
ZTEST(zwave_lr, test_exclude)
{
	const struct logged *l;

	/* As at power up. */
	zassert_ok(zwave_app_smart_start());
	other.log_len = 0;
	zassert_ok(zwave_app_learn_mode(true));
	k_sleep(SETTLE);
	l = heard(LR_EXCLUDE, 0, 0);
	zassert_not_null(l);
	zassert_not_null(heard(LR_EXCLUDE, 1, 0));
	zassert_equal(l->home_id, HOME_ID);
	zassert_equal(l->src, NODE_LR);
	zassert_equal(l->dst, ZWAVE_NODE_ID_LR_BROADCAST);
	check_info(l, 0x00);

	/* Another node's, or another network's, is not for this one. */
	zassert_ok(send_ids(LR_CONFIRM, 0, NODE_LR, true, NODE_LR + 1, HOME_ID));
	zassert_ok(send_ids(LR_CONFIRM, 0, NODE_LR, true, NODE_LR, FOREIGN_HOME_ID));
	zassert_equal(node_id(), NODE_LR);

	zassert_ok(send_ids(LR_CONFIRM, 0, NODE_LR, true, NODE_LR, HOME_ID), "not acknowledged");
	zassert_equal(node_id(), 0);
	zassert_equal(zwave_nwk_home_id(zwave_app_nwk()), nwi_home_id());
	zassert_false(answers());
}

/** The controller of another network excludes the node, 2 s after it asked (5008 clause 3.17). */
ZTEST(zwave_lr, test_exclude_foreign)
{
	zassert_ok(zwave_app_learn_mode(true));
	k_sleep(K_MSEC(1900));
	(void)send_ids(LR_CONFIRM, FOREIGN_HOME_ID, NODE_LR, false, NODE_LR, HOME_ID);
	zassert_equal(node_id(), 0);
}

/** Only a node that asked can be excluded (5006 clause 6.3.1.9.3). */
ZTEST(zwave_lr, test_exclude_unasked)
{
	zassert_ok(send_ids(LR_CONFIRM, 0, NODE_LR, true, NODE_LR, HOME_ID));
	zassert_equal(node_id(), NODE_LR);
	(void)send_ids(LR_CONFIRM, FOREIGN_HOME_ID, NODE_LR, false, NODE_LR, HOME_ID);
	zassert_equal(node_id(), NODE_LR);
}

/** A node resets itself: the Lifeline hears it, over Long Range too (5046 clause 3.2.18). */
ZTEST(zwave_lr, test_reset_locally)
{
	CTL_SEND(0x85, 0x01, 0x01, CTL);
	ctl.log_len = 0;
	zassert_ok(zwave_app_reset_locally());
	k_sleep(SETTLE);
	EXPECT(&ctl, 0x5A, 0x01);
	zassert_equal(node_id(), 0);
	zassert_false(answers());
}

/** Long Range is direct range only: no routes, no Explore Frame (5008 clause 3.13). */
ZTEST(zwave_lr, test_direct_only)
{
	static const uint8_t report[] = {0x25, 0x03, 0xFF};

	zassert_ok(zwave_mac_stop(&ctl.mac));
	other.log_len = 0;
	zassert_equal(zwave_nwk_send(zwave_app_nwk(), CTL, report, sizeof(report)), -ETIMEDOUT);
	k_sleep(SETTLE);
	zassert_equal(other.log_len, TRANSMISSIONS);
	for (size_t i = 0; i < other.log_len; i++) {
		zassert_equal(other.log[i].len, sizeof(report));
		zassert_mem_equal(other.log[i].data, report, sizeof(report));
		zassert_true(other.log[i].ack_req);
	}
	zassert_ok(zwave_mac_start(&ctl.mac));
}

/** A node included as a classic one is that only (5008 clause 3.18). */
ZTEST(zwave_lr, test_classic_only)
{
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
	zassert_ok(zwave_mac_send(&ctl.mac, &tx));
	k_sleep(SETTLE);
	zassert_equal(node_id(), DUT);

	/* It neither hears Long Range nor sends there. */
	other.log_len = 0;
	zassert_not_equal(ctl_send_on(HOME_ID, DUT, true, (const uint8_t[]){0x00}, 1), 0);
	on_lr = false;
	dut = DUT;
	CTL_SEND(0x01, 0x02);
	zassert_not_null(find(&ctl, (const uint8_t[]){0x01, 0x01}, 2));
	ARRAY_FOR_EACH(other.log, i) {
		zassert_false(i < other.log_len && other.log[i].src == DUT);
	}
}

/** Network commands may come encrypted; the answer then is too (5046 clause 4.2.7.5). */
ZTEST(zwave_lr, test_node_info_secure)
{
	uint8_t pt[ZWAVE_RADIO_MAX_FRAME_SIZE];

	include();
	s2_bootstrap_keys(KEY_AUTH);
	CS_SEND(ZWAVE_SEC_S2_AUTH, CC_LR, LR_REQUEST_NIF);
	zassert_true(cs_decrypt(ZWAVE_SEC_S2_AUTH, pt) > 8);
	zassert_equal(pt[0], CC_LR);
	zassert_equal(pt[1], LR_NIF);
	/* The others may not. */
	zassert_ok(zwave_app_learn_mode(true));
	k_sleep(SETTLE);
	CS_SEND(ZWAVE_SEC_S2_AUTH, CC_LR, LR_CONFIRM, NODE_LR >> 8, NODE_LR & 0xFF, 0xC0, 0xFF,
		0xEE, 0x01);
	zassert_equal(node_id(), NODE_LR);
}
