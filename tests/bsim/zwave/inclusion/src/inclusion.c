/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Test of adding and removing a node that only a repeater hears (5006 clauses 4.5.4.2,
 *	  4.5.4.3 and 4.5.5.3).
 *
 * Device 0 is the controller and the test, device 1 the repeater and device 2 the node; see
 * inclusion.sh for who hears whom. The two act at set times, which the test waits for.
 */

#include <string.h>
#include <bsim_args_runner.h>
#include <zephyr/device.h>
#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/kernel.h>
#include <zephyr/zwave/controller.h>
#include "zwave_test.h"

/** Device numbers. */
/** NodeIDs: none is given out twice. */
#define REPEATER                  2
#define NODE_WIDE                 3
#define NODE_SMART                4
/** Time between two steps. */
#define STEP_S                    25
/** How much later than the previous device each one acts. */
#define NODE_DELAY_MS             300
/** Longest a step may take. */
#define EVENT_WAIT                K_SECONDS(STEP_S - 1)
/** Time for a frame and its answer over the repeater. */
#define ANSWER_WAIT               K_SECONDS(1)
/** HomeIDs of the SmartStart node: from its DSK in a product (5006 Figures 4.11, 4.12). */
#define NWI_HOME_ID               0xC1234560
#define AUTH_HOME_ID              0xD7654320
/** What the DSK has in place of the second one: its first two and last bit are free. */
#define AUTH_DSK_BYTES            0x17654321
/** Generic Device Classes. */
#define GENERIC_STATIC_CONTROLLER 0x02
#define GENERIC_SWITCH_BINARY     0x10
/** A Command Class and its two commands. */
#define CC_TEST                   0x25
#define CMD_REQUEST               0x02
#define CMD_ANSWER                0x03

/** What the end nodes do, one step every @ref STEP_S. */
enum step {
	/** Out of the way while the controller forms its network. */
	STEP_START,
	/** The repeater joins. */
	STEP_ADD_REPEATER,
	/** The node joins through it. */
	STEP_ADD_WIDE,
	/** The node leaves through it. */
	STEP_REMOVE_WIDE,
	/** The node waits for SmartStart. */
	STEP_SMART_START,
	/** The node, now in the network, says so. */
	STEP_INCLUDED,
};

static const struct device *const radio = DEVICE_DT_GET(DT_CHOSEN(zephyr_zwave_radio));

static struct zwave_nwk nwk;
static struct zwave_ctl ctl;

/**
 * @brief Sleep until a step begins, a little later on the nodes: what repeats every 2 s would
 *	  always collide with what the controller, which they do not hear, sends every 2 s.
 */
static void wait_step(enum step step)
{
	k_sleep(K_TIMEOUT_ABS_MS(step * STEP_S * MSEC_PER_SEC + get_device_nbr() * NODE_DELAY_MS));
}

static void end_node_rx(struct zwave_nwk *n, const struct zwave_nwk_rx *rx)
{
	static const uint8_t answer[] = {CC_TEST, CMD_ANSWER};

	if (rx->len >= sizeof(answer) && rx->data[0] == CC_TEST && rx->data[1] == CMD_REQUEST) {
		(void)zwave_nwk_send(n, rx->src, answer, sizeof(answer));
	}
}

/** Expect that the node has its routes to the SUC, over the repeater. */
static void check_suc_route(void)
{
	const struct zwave_nwk_route *r = zwave_nwk_return_route(&nwk, ZWAVE_CTL_NODE_ID, 0);

	__ASSERT(r != NULL && r->hops == 1 && r->repeaters[0] == REPEATER &&
			 (r->flags & ZWAVE_NWK_ROUTE_SUC) != 0,
		 "no route to the SUC");
}

/** Be the repeater or the node. */
static void end_node_run(bool repeater)
{
	static const uint8_t ccs[] = {CC_TEST};
	static const struct zwave_nwk_node_info info = {
		.generic = GENERIC_SWITCH_BINARY,
		.cmd_classes = ccs,
		.cmd_classes_len = sizeof(ccs),
	};
	static const struct zwave_nwk_cb cb = {.rx = end_node_rx};

	__ASSERT_NO_MSG(zwave_nwk_init(&nwk, radio, &info, &cb) == 0);
	__ASSERT_NO_MSG(zwave_nwk_start(&nwk, 0, ZWAVE_NODE_ID_UNINIT) == 0);
	if (repeater) {
		wait_step(STEP_ADD_REPEATER);
		__ASSERT_NO_MSG(zwave_nwk_learn_mode(&nwk, true) == 0);
		k_sleep(K_FOREVER);
	}
	wait_step(STEP_ADD_WIDE);
	__ASSERT_NO_MSG(zwave_nwk_learn_mode(&nwk, true) == 0);
	wait_step(STEP_REMOVE_WIDE);
	check_suc_route();
	__ASSERT_NO_MSG(zwave_nwk_learn_mode(&nwk, true) == 0);
	wait_step(STEP_SMART_START);
	__ASSERT_NO_MSG(zwave_nwk_node_id(&nwk) == ZWAVE_NODE_ID_UNINIT);
	__ASSERT_NO_MSG(zwave_nwk_smart_start(&nwk, NWI_HOME_ID, AUTH_HOME_ID) == 0);
	wait_step(STEP_INCLUDED);
	check_suc_route();
	__ASSERT_NO_MSG(zwave_nwk_smart_start(&nwk, NWI_HOME_ID, AUTH_HOME_ID) == 0);
	k_sleep(K_FOREVER);
}

/** Last controller event and its NodeID. */
static enum zwave_ctl_event last_event;
static uint8_t last_event_id;
/** Given at every event but @ref ZWAVE_CTL_EVT_NODE_FOUND. */
static K_SEM_DEFINE(event_sem, 0, K_SEM_MAX_LIMIT);
/** Given when the node says that it waits for SmartStart, and that it is in a network. */
static K_SEM_DEFINE(prime_sem, 0, 1);
static K_SEM_DEFINE(included_sem, 0, 1);
/** Given at every answer. */
static K_SEM_DEFINE(answer_sem, 0, 1);

static void ctl_event(struct zwave_ctl *c, enum zwave_ctl_event event, uint16_t node_id)
{
	ARG_UNUSED(c);

	if (event != ZWAVE_CTL_EVT_NODE_FOUND) {
		last_event = event;
		last_event_id = node_id;
		k_sem_give(&event_sem);
	}
}

/** Add the node as soon as it is there: what an application with its DSK does. */
static void ctl_smart_start(struct zwave_ctl *c, uint32_t nwi_home_id,
			    const struct zwave_ctl_nif *nif, bool lr)
{
	int err;
	TEST_ASSERT(nwi_home_id == NWI_HOME_ID, "nwi_home_id is %lld, not NWI_HOME_ID",
		    (long long)(nwi_home_id));
	TEST_ASSERT(!lr, "lr is true");
	if (nif == NULL) {
		k_sem_give(&included_sem);
		return;
	}
	TEST_ASSERT(nif->node.generic == GENERIC_SWITCH_BINARY,
		    "nif->node.generic is %lld, not GENERIC_SWITCH_BINARY",
		    (long long)(nif->node.generic));
	err = zwave_ctl_smart_start_add(c, nwi_home_id, AUTH_DSK_BYTES, false);
	TEST_ASSERT(err == 0, "zwave_ctl_smart_start_add failed (err %d)", err);
	k_sem_give(&prime_sem);
}

static void ctl_rx(struct zwave_nwk *n, const struct zwave_nwk_rx *rx)
{
	ARG_UNUSED(n);

	if (rx->len >= 2 && rx->data[0] == CC_TEST && rx->data[1] == CMD_ANSWER) {
		k_sem_give(&answer_sem);
	}
}

/** Expect one event in this step. */
static void expect(enum zwave_ctl_event event, uint8_t node_id)
{
	TEST_ASSERT(k_sem_take(&event_sem, EVENT_WAIT) == 0, "no event");
	TEST_ASSERT(last_event == event, "event %d", last_event);
	TEST_ASSERT(last_event_id == node_id, "NodeID %u", last_event_id);
}

/** Expect that the node is behind the repeater, and that it answers. */
static void check_node(uint8_t id)
{
	int err;
	const uint8_t request[] = {CC_TEST, CMD_REQUEST};
	struct zwave_ctl_node node;

	err = zwave_ctl_node(&ctl, id, &node);
	TEST_ASSERT(err == 0, "zwave_ctl_node failed (err %d)", err);
	TEST_ASSERT(node.neighbours[0] == BIT(REPEATER - 1), "neighbours %02x", node.neighbours[0]);
	k_sem_reset(&answer_sem);
	err = zwave_nwk_send(&nwk, id, request, sizeof(request));
	TEST_ASSERT(err == 0, "zwave_nwk_send failed (err %d)", err);
	TEST_ASSERT(k_sem_take(&answer_sem, ANSWER_WAIT) == 0, "no answer");
}

/** A node out of direct range joins, leaves and joins by SmartStart. */
static void test_over_repeater(void)
{
	int err;
	TEST_START("controller");

	static const struct zwave_nwk_node_info info = {
		.basic = ZWAVE_NWK_BASIC_STATIC_CONTROLLER,
		.generic = GENERIC_STATIC_CONTROLLER,
	};
	static const struct zwave_nwk_cb nwk_cb = {.rx = ctl_rx};
	static const struct zwave_ctl_cb ctl_cb = {
		.event = ctl_event,
		.smart_start = ctl_smart_start,
	};

	err = zwave_ctl_init(&ctl, &nwk, radio, &info, &nwk_cb, &ctl_cb);
	TEST_ASSERT(err == 0, "zwave_ctl_init failed (err %d)", err);
	err = zwave_ctl_start(&ctl);
	TEST_ASSERT(err == 0, "zwave_ctl_start failed (err %d)", err);

	wait_step(STEP_ADD_REPEATER);
	err = zwave_ctl_add_node(&ctl, ZWAVE_CTL_WIDE);
	TEST_ASSERT(err == 0, "zwave_ctl_add_node failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_NODE_ADDED, REPEATER);

	/* Direct range alone does not reach the node. */
	wait_step(STEP_ADD_WIDE);
	err = zwave_ctl_add_node(&ctl, ZWAVE_CTL_WIDE);
	TEST_ASSERT(err == 0, "zwave_ctl_add_node failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_NODE_ADDED, NODE_WIDE);
	check_node(NODE_WIDE);

	wait_step(STEP_REMOVE_WIDE);
	err = zwave_ctl_remove_node(&ctl, ZWAVE_CTL_WIDE);
	TEST_ASSERT(err == 0, "zwave_ctl_remove_node failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_NODE_REMOVED, NODE_WIDE);
	err = zwave_ctl_node(&ctl, NODE_WIDE, NULL);
	TEST_ASSERT(err == -ENOENT, "zwave_ctl_node returned %d, not -ENOENT", err);

	err = zwave_ctl_smart_start(&ctl, true);
	TEST_ASSERT(err == 0, "zwave_ctl_smart_start failed (err %d)", err);
	wait_step(STEP_SMART_START);
	TEST_ASSERT(k_sem_take(&prime_sem, EVENT_WAIT) == 0, "no Prime");
	expect(ZWAVE_CTL_EVT_NODE_ADDED, NODE_SMART);
	check_node(NODE_SMART);

	wait_step(STEP_INCLUDED);
	TEST_ASSERT(k_sem_take(&included_sem, EVENT_WAIT) == 0, "not told that it is included");
	err = zwave_ctl_smart_start(&ctl, false);
	TEST_ASSERT(err == 0, "zwave_ctl_smart_start failed (err %d)", err);

	/* A node that does not come: the wait ends by itself. */
	err = zwave_ctl_smart_start_add(&ctl, NWI_HOME_ID, AUTH_HOME_ID, false);
	TEST_ASSERT(err == 0, "zwave_ctl_smart_start_add failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_NODE_FAILED, ZWAVE_NODE_ID_UNINIT);
	TEST_ASSERT(zwave_ctl_update_neighbours(&ctl, REPEATER, false) == 0, "still waiting");
	expect(ZWAVE_CTL_EVT_NEIGHBOURS_UPDATED, REPEATER);

	ZWAVE_TEST_PASS_AND_EXIT("controller");
}

/** Be the repeater, which is no failure until it asserts. */
static void repeater_main(void)
{
	TEST_PASS("repeater");
	end_node_run(true);
}

/** Be the node, which is no failure until it asserts. */
static void node_main(void)
{
	TEST_PASS("node");
	end_node_run(false);
}

static const struct bst_test_instance inclusion_tests[] = {
	{.test_id = "controller", .test_main_f = test_over_repeater},
	{.test_id = "repeater", .test_main_f = repeater_main},
	{.test_id = "node", .test_main_f = node_main},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_inclusion_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, inclusion_tests);
}

bst_test_install_t test_installers[] = {
	test_inclusion_install,
	NULL,
};

int main(void)
{
	bst_main();

	return 0;
}
