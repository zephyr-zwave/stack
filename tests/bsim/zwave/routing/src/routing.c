/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Test of routing in a network of three devices: a controller, a repeater and an FL node
 *	  that the controller loses direct range to (5006 clause 4.5.1).
 */

#include <string.h>
#include <bsim_args_runner.h>
#include <zephyr/device.h>
#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/zwave/app.h>
#include <zephyr/zwave/controller.h>
#include "zwave_test.h"

#include "nwk_internal.h"

/** Device numbers. */
/** NodeIDs they get. */
#define REPEATER      2
#define FL_NODE       3
/** When the end nodes enter learn mode. */
#define JOIN_REPEATER K_TIMEOUT_ABS_MS(2000)
#define JOIN_FL_NODE  K_TIMEOUT_ABS_MS(25000)
/** After the cut that routing.sh sets up, and after the FL node's S2 bootstrapping. */
#define CUT           K_TIMEOUT_ABS_MS(52000)
/** When the FL node's radio stops. */
#define FL_NODE_DEAD  K_TIMEOUT_ABS_MS(120000)
/** Longest wait for a node to be added or asked for its neighbours. */
#define EVENT_WAIT    K_SECONDS(22)
/** Longest wait for a report. */
#define REPORT_WAIT   K_SECONDS(3)
/**
 * Longest time for a frame over a known route: a beam, two hops and their acknowledgements. The
 * FL node may miss a fragmented beam, of JP and KR, at its first check.
 */
#define ROUTED_MAX_MS                                                                              \
	(IS_ENABLED(CONFIG_ZWAVE_MAC_REGION_JP) || IS_ENABLED(CONFIG_ZWAVE_MAC_REGION_KR) ? 2200   \
											  : 1500)
/** Time after which an FL node sleeps again (5046 clause 8.4.8), with a margin. */
#define FL_SLEEP                  K_MSEC(3000)
/** Generic Device Class: Static Controller (5046 clause 7.3.5). */
#define GENERIC_STATIC_CONTROLLER 0x02
/** Generic Device Class: Binary Switch. */
#define GENERIC_SWITCH_BINARY     0x10
/** Beam capability, in the second capability byte of a node (5006 clause 4.3.2.1). */
#define NIF1_BEAM                 BIT(4)
/** Destination Wake Up extension of a 1000 ms FL node (5006 Table 4.8). */
#define WAKE_1000MS               BIT(6)
/** Binary Switch Command Class, and its commands. */
#define CC_SWITCH_BINARY          0x25
#define SWITCH_BINARY_SET         0x01
#define SWITCH_BINARY_GET         0x02
#define SWITCH_BINARY_REPORT      0x03

static const struct device *const radio = DEVICE_DT_GET(DT_CHOSEN(zephyr_zwave_radio));

static void end_node_switch(bool on)
{
	printk("switch %s\n", on ? "on" : "off");
}

/** Be the repeater or the FL node. */
static void end_node_run(bool fl)
{
	static struct zwave_app_info info = {
		.generic = GENERIC_SWITCH_BINARY,
		.role_type = ZWAVE_PLUS_ROLE_END_NODE_ALWAYS_ON,
	};
	static const struct zwave_app_cb cb = {.switch_set = end_node_switch};

	if (fl) {
		info.role_type = ZWAVE_PLUS_ROLE_END_NODE_LISTENING_SLEEPING;
		info.fl_interval_ms = ZWAVE_MAC_FL_1000MS;
	}
	__ASSERT_NO_MSG(zwave_app_init(radio, &info, &cb) == 0);
	__ASSERT_NO_MSG(settings_load() == 0);
	__ASSERT_NO_MSG(zwave_app_resume() == 0);

	k_sleep(fl ? JOIN_FL_NODE : JOIN_REPEATER);
	__ASSERT_NO_MSG(zwave_app_learn_mode(true) == 0);
	if (fl) {
		k_sleep(FL_NODE_DEAD);
		__ASSERT_NO_MSG(zwave_mac_stop(&zwave_app_nwk()->mac) == 0);
	}
	k_sleep(K_FOREVER);
}

/** What the controller advertises. */
static const struct zwave_nwk_node_info ctl_info = {
	.basic = ZWAVE_NWK_BASIC_STATIC_CONTROLLER,
	.generic = GENERIC_STATIC_CONTROLLER,
};

static struct zwave_nwk nwk;
static struct zwave_ctl ctl;

/** Last controller event and its NodeID. */
static enum zwave_ctl_event last_event;
static uint8_t last_event_id;
/** Given at every event but @ref ZWAVE_CTL_EVT_NODE_FOUND. */
static K_SEM_DEFINE(event_sem, 0, K_SEM_MAX_LIMIT);
/** Value of the last Binary Switch Report. */
static uint8_t report;
/** Given at every one. */
static K_SEM_DEFINE(report_sem, 0, K_SEM_MAX_LIMIT);

static void ctl_event(struct zwave_ctl *c, enum zwave_ctl_event event, uint16_t node_id)
{
	ARG_UNUSED(c);

	if (event == ZWAVE_CTL_EVT_NODE_FOUND) {
		return;
	}
	last_event = event;
	last_event_id = node_id;
	k_sem_give(&event_sem);
}

static void nwk_rx(struct zwave_nwk *n, const struct zwave_nwk_rx *rx)
{
	ARG_UNUSED(n);

	if (rx->src == FL_NODE && rx->len >= 3 && rx->data[0] == CC_SWITCH_BINARY &&
	    rx->data[1] == SWITCH_BINARY_REPORT) {
		report = rx->data[2];
		k_sem_give(&report_sem);
	}
}

static void nwk_event(struct zwave_nwk *n, enum zwave_nwk_event event)
{
	ARG_UNUSED(n);
	ARG_UNUSED(event);
}

static const struct zwave_nwk_cb nwk_cb = {.rx = nwk_rx, .event = nwk_event};
static const struct zwave_ctl_cb ctl_cb = {.event = ctl_event};

/** Wait for a controller event. */
static void expect(enum zwave_ctl_event event, uint8_t node_id)
{
	TEST_ASSERT(k_sem_take(&event_sem, EVENT_WAIT) == 0, "no event of node %u", node_id);
	TEST_ASSERT(last_event == event, "event %d", last_event);
	TEST_ASSERT(last_event_id == node_id, "NodeID %u", last_event_id);
}

/** Expect the neighbours of a node, among the first eight. */
static void check_neighbours(uint8_t id, bool repeaters_only, uint8_t mask)
{
	uint8_t got[ZWAVE_NWK_NODE_MASK_SIZE];

	zwave_ctl_neighbours(&ctl, id, repeaters_only, got);
	TEST_ASSERT(got[0] == mask, "neighbours of node %u: %02x", id, got[0]);
}

/** Switch the FL node, once it sleeps, and read it back; returns how long the first took. */
static int64_t check_switch(uint8_t value)
{
	int err;
	const uint8_t set[] = {CC_SWITCH_BINARY, SWITCH_BINARY_SET, value};
	const uint8_t get[] = {CC_SWITCH_BINARY, SWITCH_BINARY_GET};
	int64_t start;
	int64_t took;

	k_sleep(FL_SLEEP);
	k_sem_reset(&report_sem);
	start = k_uptime_get();
	err = zwave_nwk_send(&nwk, FL_NODE, set, sizeof(set));
	TEST_ASSERT(err == 0, "zwave_nwk_send failed (err %d)", err);
	took = k_uptime_get() - start;
	err = zwave_nwk_send(&nwk, FL_NODE, get, sizeof(get));
	TEST_ASSERT(err == 0, "zwave_nwk_send failed (err %d)", err);
	TEST_ASSERT(k_sem_take(&report_sem, REPORT_WAIT) == 0, "no report");
	TEST_ASSERT(report == value, "report %u", report);

	return took;
}

/** A node moves out of the controller's range (5006 clauses 4.3.2, 4.5.1 and 4.5.6). */
static void test_fl_node_behind_repeater(void)
{
	int err;
	TEST_START("controller");

	struct zwave_nwk_route route;
	int64_t took;

	err = zwave_ctl_init(&ctl, &nwk, radio, &ctl_info, &nwk_cb, &ctl_cb);
	TEST_ASSERT(err == 0, "zwave_ctl_init failed (err %d)", err);
	err = zwave_ctl_start(&ctl);
	TEST_ASSERT(err == 0, "zwave_ctl_start failed (err %d)", err);
	err = zwave_ctl_add_node(&ctl, ZWAVE_CTL_DIRECT);
	TEST_ASSERT(err == 0, "zwave_ctl_add_node failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_NODE_ADDED, REPEATER);
	err = zwave_ctl_add_node(&ctl, ZWAVE_CTL_DIRECT);
	TEST_ASSERT(err == 0, "zwave_ctl_add_node failed (err %d)", err);
	k_sleep(JOIN_FL_NODE);
	expect(ZWAVE_CTL_EVT_NODE_ADDED, FL_NODE);
	check_neighbours(FL_NODE, false, BIT(ZWAVE_CTL_NODE_ID - 1) | BIT(REPEATER - 1));
	check_neighbours(REPEATER, false, BIT(ZWAVE_CTL_NODE_ID - 1) | BIT(FL_NODE - 1));
	check_neighbours(REPEATER, true, BIT(ZWAVE_CTL_NODE_ID - 1));
	(void)check_switch(0xFF);

	/* Direct range fails, then the route through the repeater, which sends the beam. */
	k_sleep(CUT);
	(void)check_switch(0x00);
	/* That one is known now, so that nothing but the repeater's beam wakes the node. */
	took = check_switch(0xFF);
	TEST_ASSERT(took < ROUTED_MAX_MS, "took %lld ms", took);

	/* Asked anew, over the route, the FL node finds the repeater alone. */
	err = zwave_ctl_update_neighbours(&ctl, ZWAVE_CTL_NODE_ID, false);
	TEST_ASSERT(err == -ENOENT, "zwave_ctl_update_neighbours returned %d, not -ENOENT", err);
	err = zwave_ctl_update_neighbours(&ctl, FL_NODE, false);
	TEST_ASSERT(err == 0, "zwave_ctl_update_neighbours failed (err %d)", err);
	err = zwave_ctl_update_neighbours(&ctl, REPEATER, false);
	TEST_ASSERT(err == -EBUSY, "zwave_ctl_update_neighbours returned %d, not -EBUSY", err);
	expect(ZWAVE_CTL_EVT_NEIGHBOURS_UPDATED, FL_NODE);
	check_neighbours(FL_NODE, false, BIT(REPEATER - 1));
	check_neighbours(ZWAVE_CTL_NODE_ID, false, BIT(REPEATER - 1));
	/* The repeater wakes the FL node to find it. */
	err = zwave_ctl_update_neighbours(&ctl, REPEATER, false);
	TEST_ASSERT(err == 0, "zwave_ctl_update_neighbours failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_NEIGHBOURS_UPDATED, REPEATER);
	check_neighbours(REPEATER, false, BIT(ZWAVE_CTL_NODE_ID - 1) | BIT(FL_NODE - 1));
	TEST_ASSERT(ctl.nodes[REPEATER - 1].neighbours[0] ==
			    (BIT(ZWAVE_CTL_NODE_ID - 1) | BIT(FL_NODE - 1)),
		    "it did not find both");

	err = zwave_ctl_assign_return_routes(&ctl, FL_NODE, ZWAVE_CTL_NODE_ID);
	TEST_ASSERT(err == 0, "zwave_ctl_assign_return_routes failed (err %d)", err);
	err = zwave_ctl_assign_return_routes(&ctl, REPEATER, FL_NODE);
	TEST_ASSERT(err == 0, "zwave_ctl_assign_return_routes failed (err %d)", err);
	err = zwave_ctl_assign_return_routes(&ctl, FL_NODE, FL_NODE + 1);
	TEST_ASSERT(err == -ENOENT, "zwave_ctl_assign_return_routes returned %d, not -ENOENT", err);
	(void)check_switch(0x00);
	err = zwave_ctl_delete_return_routes(&ctl, FL_NODE, false);
	TEST_ASSERT(err == 0, "zwave_ctl_delete_return_routes failed (err %d)", err);

	/* A repeater that sends no beams is no way to an FL node. */
	ctl.nodes[REPEATER - 1].capability[1] &= ~NIF1_BEAM;
	err = zwave_ctl_routes(&ctl, ZWAVE_CTL_NODE_ID, FL_NODE, &route, 1);
	TEST_ASSERT(err == 0, "zwave_ctl_routes failed (err %d)", err);
	ctl.nodes[REPEATER - 1].capability[1] |= NIF1_BEAM;
	TEST_ASSERT(zwave_ctl_routes(&ctl, ZWAVE_CTL_NODE_ID, FL_NODE, &route, 1) == 1,
		    "zwave_ctl_routes(...) is not 1");

	/* It answers, so it stays; then it does not. */
	err = zwave_ctl_remove_failed(&ctl, FL_NODE);
	TEST_ASSERT(err == -EADDRINUSE, "zwave_ctl_remove_failed returned %d, not -EADDRINUSE",
		    err);
	TEST_ASSERT(k_uptime_get() < k_ticks_to_ms_floor64(Z_TICK_ABS(FL_NODE_DEAD.ticks)),
		    "the test takes too long");
	k_sleep(FL_NODE_DEAD);
	k_sleep(FL_SLEEP);
	err = zwave_ctl_remove_failed(&ctl, FL_NODE);
	TEST_ASSERT(err == 0, "zwave_ctl_remove_failed failed (err %d)", err);
	check_neighbours(REPEATER, false, BIT(ZWAVE_CTL_NODE_ID - 1));

	ZWAVE_TEST_PASS_AND_EXIT("controller");
}

/** Be the repeater, which is no failure until it asserts. */
static void repeater_main(void)
{
	TEST_PASS("repeater");
	end_node_run(false);
}

/** Be the FL node, which is no failure until it asserts. */
static void fl_node_main(void)
{
	TEST_PASS("fl_node");
	end_node_run(true);
}

/** Frames routed to the FL node with its wake up, by their value of Hops. */
static atomic_t routed_hops[2];

/** Check the routing header of a frame routed to the FL node (5012 3.9 and 3.10). */
static void sniffer_rx(struct zwave_mac *m, const struct zwave_mac_frame *f, void *user_data)
{
	struct zwave_nwk_rhdr h;

	ARG_UNUSED(m);
	ARG_UNUSED(user_data);

	if (!f->routed || f->dst != FL_NODE ||
	    zwave_nwk_rhdr_decode(f->payload, f->payload_len, f->ch3, &h) < 0 || h.reply ||
	    h.r_err) {
		return;
	}
	/* In 3 channels it is header type 0x08 on the air, which the decoder reports so too. */
	TEST_ASSERT(f->header_type == ZWAVE_MAC_HDR_SINGLECAST, "header type %u", f->header_type);
	TEST_ASSERT(!h.r_ack && !h.speed_modified, "R-Ack or Routed Speed Modified");
	TEST_ASSERT(h.repeaters == 1 && h.repeater[0] == REPEATER, "%u repeaters", h.repeaters);
	TEST_ASSERT(h.hops < ARRAY_SIZE(routed_hops), "Hops %u", h.hops);
	/* The first attempt may carry no wake up, in case the node is awake (NWK:0185.1). */
	if (h.ext_len == 0 && h.dst_wake_up == 0) {
		return;
	}
	if (f->ch3) {
		TEST_ASSERT(h.dst_wake_up == ZWAVE_NWK_DST_WAKE_UP_FRAGMENTED && h.ext_len == 0,
			    "Destination Wake Up %u, extension of %u", h.dst_wake_up, h.ext_len);
	} else {
		TEST_ASSERT(h.ext_len == 1 && h.ext_type == 0 && h.ext_body[0] == WAKE_1000MS,
			    "extension of %u, type %u", h.ext_len, h.ext_type);
	}
	atomic_inc(&routed_hops[h.hops]);
}

/** Listen to all of it. */
static void sniffer_main(void)
{
	static struct zwave_mac mac;

	TEST_START("sniffer");
	__ASSERT_NO_MSG(zwave_mac_init(&mac, radio, sniffer_rx, NULL) == 0);
	zwave_mac_set_promiscuous(&mac, true);
	__ASSERT_NO_MSG(zwave_mac_start(&mac) == 0);
	k_sleep(FL_NODE_DEAD);
	TEST_ASSERT(atomic_get(&routed_hops[0]) > 0 && atomic_get(&routed_hops[1]) > 0,
		    "%ld sent and %ld repeated", atomic_get(&routed_hops[0]),
		    atomic_get(&routed_hops[1]));
	TEST_PASS("sniffer");
}

static const struct bst_test_instance routing_tests[] = {
	{.test_id = "sniffer", .test_main_f = sniffer_main},
	{.test_id = "controller", .test_main_f = test_fl_node_behind_repeater},
	{.test_id = "repeater", .test_main_f = repeater_main},
	{.test_id = "fl_node", .test_main_f = fl_node_main},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_routing_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, routing_tests);
}

bst_test_install_t test_installers[] = {
	test_routing_install,
	NULL,
};

int main(void)
{
	bst_main();

	return 0;
}
