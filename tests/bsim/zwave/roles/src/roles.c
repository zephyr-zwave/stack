/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Test of the roles of controllers: two of them in one network (5006 clauses 4.5.7 to
 *	  4.5.9).
 *
 * Devices 0 and 1 are the controllers A and B, devices 2 and 3 the end nodes C and D. Nothing but
 * the air connects them, so each one does its part of a step at a set time and checks it.
 */

#include <string.h>
#include <bsim_args_runner.h>
#include <zephyr/device.h>
#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/kernel.h>
#include <zephyr/zwave/controller.h>
#include "zwave_test.h"

/** NodeIDs in the network that A forms; the SIS that B becomes does not know that 5 was used. */
#define A                         1
#define C                         2
#define B                         3
#define D_BY_B                    4
#define D_BY_A                    5
#define D_BY_SIS                  5
#define A_CREATED                 6
/** NodeIDs in A's second network, which it hands to B. */
#define A_SECOND                  1
#define B_SECOND                  2
/** Time between two steps. */
#define STEP_S                    20
/** Longest wait for an event of a step. */
#define EVENT_WAIT                K_SECONDS(STEP_S - 4)
/** Time after which what one device does is over on the other too. */
#define SETTLE                    K_SECONDS(STEP_S - 3)
/** When a step has a second part. */
#define SECOND_PART               K_SECONDS(10)
/** Generic Device Classes. */
#define GENERIC_STATIC_CONTROLLER 0x02
#define GENERIC_SWITCH_BINARY     0x10
/** What the end nodes support. */
#define CC_SWITCH_BINARY          0x25
/** Z-Wave Protocol Command Class, and two commands that a node of today does not send. */
#define CC_PROTOCOL               0x01
#define CMD_STATIC_ROUTE_REQUEST  0x15
#define CMD_LOST                  0x16

/** What happens, one step every @ref STEP_S. */
enum step {
	STEP_START,
	/** A adds C, which gets routes to the SUC. */
	STEP_ADD_C,
	/** A adds B, which gets the node list. */
	STEP_ADD_B,
	/** B adds D for the SIS, A. */
	STEP_B_ADDS,
	/** B removes D for the SIS. */
	STEP_B_REMOVES,
	/** A adds D, and B gets an update. */
	STEP_UPDATE_ADDED,
	/** A removes D, and B gets an update. */
	STEP_UPDATE_REMOVED,
	/** C asks for routes, then for help. */
	STEP_C_ASKS,
	/** A makes B the SIS. */
	STEP_GIVE_SIS,
	/** A adds D for the SIS, B. */
	STEP_A_ADDS,
	/** B removes A, which forms another network. */
	STEP_A_LEAVES,
	/** B, the SIS of a network that lost its primary controller, makes A that. */
	STEP_CREATE,
	/** A hands a network of its own to B, which formed one too. */
	STEP_SHIFT,
	/** B gives A its node list once more. */
	STEP_COPY,
	/** B hands the network back to A, which knows B as the SIS until then. */
	STEP_SHIFT_BACK,
	STEP_END,
};

static const struct device *const radio = DEVICE_DT_GET(DT_CHOSEN(zephyr_zwave_radio));

static struct zwave_nwk nwk;
static struct zwave_ctl ctl;

/** Controller events and their NodeIDs, but @ref ZWAVE_CTL_EVT_NODE_FOUND. */
struct event {
	enum zwave_ctl_event event;
	uint8_t node_id;
};
K_MSGQ_DEFINE(events, sizeof(struct event), 8, 4);

/** The last node that the other controller registered. */
static uint8_t registered_id;
/** What it told: @c generic is 0 for a node that left. */
static struct zwave_ctl_nif registered;

/** Sleep until a step begins. */
static void wait_step(enum step step)
{
	k_sleep(K_TIMEOUT_ABS_MS(step * STEP_S * MSEC_PER_SEC));
}

static void ctl_event(struct zwave_ctl *c, enum zwave_ctl_event event, uint16_t node_id)
{
	const struct event e = {event, node_id};

	ARG_UNUSED(c);

	if (event != ZWAVE_CTL_EVT_NODE_FOUND) {
		TEST_ASSERT(k_msgq_put(&events, &e, K_NO_WAIT) == 0,
			    "k_msgq_put(&events, &e, K_NO_WAIT) is not 0");
	}
}

static void ctl_registered(struct zwave_ctl *c, uint16_t node_id, const struct zwave_ctl_nif *nif)
{
	ARG_UNUSED(c);

	registered_id = node_id;
	registered = nif != NULL ? *nif : (struct zwave_ctl_nif){0};
}

/** Expect the next event. */
static void expect(enum zwave_ctl_event event, uint8_t node_id)
{
	struct event e;

	TEST_ASSERT(k_msgq_get(&events, &e, EVENT_WAIT) == 0, "no event %d", event);
	TEST_ASSERT(e.event == event, "event %d, not %d", e.event, event);
	TEST_ASSERT(e.node_id == node_id, "NodeID %u, not %u", e.node_id, node_id);
}

/** Expect the roles of this controller. */
static void check_role(uint8_t suc_id, bool primary, bool formed)
{
	struct zwave_ctl_role role;

	zwave_ctl_get_role(&ctl, &role);
	TEST_ASSERT(role.suc_id == suc_id, "SUC %u", role.suc_id);
	TEST_ASSERT(role.sis == (suc_id != 0), "role.sis is %lld, not (suc_id != 0)",
		    (long long)(role.sis));
	TEST_ASSERT(role.primary == primary, "role.primary is %lld, not primary",
		    (long long)(role.primary));
	TEST_ASSERT(role.formed == formed, "role.formed is %lld, not formed",
		    (long long)(role.formed));
}

/** Expect that the node list holds these nodes, bit 0 for NodeID 1, all neighbours. */
static void check_nodes(uint8_t nodes)
{
	uint8_t mask[ZWAVE_NWK_NODE_MASK_SIZE];

	for (int id = 1; id <= BITS_PER_BYTE; id++) {
		const bool there = (nodes & BIT(id - 1)) != 0;

		TEST_ASSERT(zwave_ctl_node(&ctl, id, NULL) == (there ? 0 : -ENOENT), "node %d", id);
		zwave_ctl_neighbours(&ctl, id, false, mask);
		TEST_ASSERT(mask[0] == (there ? nodes & ~BIT(id - 1) : 0), "neighbours of %d: %02x",
			    id, mask[0]);
	}
}

/** Start the controller as after a reset, from what is stored. */
static void restart(void)
{
	int err;
	static const struct zwave_nwk_node_info info = {
		.basic = ZWAVE_NWK_BASIC_STATIC_CONTROLLER,
		.generic = GENERIC_STATIC_CONTROLLER,
	};
	static const struct zwave_nwk_cb nwk_cb = {0};
	static const struct zwave_ctl_cb ctl_cb = {
		.event = ctl_event,
		.registered = ctl_registered,
	};

	(void)zwave_radio_stop(radio);
	err = zwave_ctl_init(&ctl, &nwk, radio, &info, &nwk_cb, &ctl_cb);
	TEST_ASSERT(err == 0, "zwave_ctl_init failed (err %d)", err);
	err = zwave_ctl_start(&ctl);
	TEST_ASSERT(err == 0, "zwave_ctl_start failed (err %d)", err);
}

/** Controller A: forms the network, then gives it away. */
static void run_a(void)
{
	int err;
	restart();
	check_role(A, true, true);
	TEST_ASSERT(zwave_ctl_request_update(&ctl) == -ENOENT, "it is the SUC");

	wait_step(STEP_ADD_C);
	err = zwave_ctl_add_node(&ctl, ZWAVE_CTL_DIRECT);
	TEST_ASSERT(err == 0, "zwave_ctl_add_node failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_NODE_ADDED, C);
	TEST_ASSERT(zwave_ctl_learn_mode(&ctl, ZWAVE_CTL_LEARN_LEAVE) == -EPERM, "C needs it");

	wait_step(STEP_ADD_B);
	err = zwave_ctl_add_node(&ctl, ZWAVE_CTL_WIDE);
	TEST_ASSERT(err == 0, "zwave_ctl_add_node failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_NODE_ADDED, B);
	check_nodes(BIT(A - 1) | BIT(B - 1) | BIT(C - 1));
	TEST_ASSERT(zwave_ctl_shift_primary(&ctl, ZWAVE_CTL_DIRECT) == -EPERM, "it is the SIS");

	wait_step(STEP_B_ADDS);
	k_sleep(SETTLE);
	TEST_ASSERT(registered_id == D_BY_B, "registered_id is %lld, not D_BY_B",
		    (long long)(registered_id));
	TEST_ASSERT(registered.node.generic == GENERIC_SWITCH_BINARY,
		    "registered.node.generic is %lld, not GENERIC_SWITCH_BINARY",
		    (long long)(registered.node.generic));
	TEST_ASSERT(registered.cmd_classes_len == 1, "registered.cmd_classes_len is %lld, not 1",
		    (long long)(registered.cmd_classes_len));
	check_nodes(BIT(A - 1) | BIT(B - 1) | BIT(C - 1) | BIT(D_BY_B - 1));

	wait_step(STEP_B_REMOVES);
	k_sleep(SETTLE);
	TEST_ASSERT(registered_id == D_BY_B, "registered_id is %lld, not D_BY_B",
		    (long long)(registered_id));
	TEST_ASSERT(registered.node.generic == 0, "registered.node.generic is %lld, not 0",
		    (long long)(registered.node.generic));
	check_nodes(BIT(A - 1) | BIT(B - 1) | BIT(C - 1));

	wait_step(STEP_UPDATE_ADDED);
	err = zwave_ctl_add_node(&ctl, ZWAVE_CTL_DIRECT);
	TEST_ASSERT(err == 0, "zwave_ctl_add_node failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_NODE_ADDED, D_BY_A);

	wait_step(STEP_UPDATE_REMOVED);
	err = zwave_ctl_remove_node(&ctl, ZWAVE_CTL_DIRECT);
	TEST_ASSERT(err == 0, "zwave_ctl_remove_node failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_NODE_REMOVED, D_BY_A);

	wait_step(STEP_GIVE_SIS);
	TEST_ASSERT(zwave_ctl_set_suc(&ctl, B, true) == -EPERM, "there is a SUC");
	err = zwave_ctl_set_suc(&ctl, A, false);
	TEST_ASSERT(err == 0, "zwave_ctl_set_suc failed (err %d)", err);
	check_role(0, true, true);
	TEST_ASSERT(zwave_ctl_set_suc(&ctl, C, true) == -ENOENT, "an end node");
	err = zwave_ctl_set_suc(&ctl, B, true);
	TEST_ASSERT(err == 0, "zwave_ctl_set_suc failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_SUC_CHANGED, B);
	check_role(B, false, true);

	wait_step(STEP_A_ADDS);
	err = zwave_ctl_add_node(&ctl, ZWAVE_CTL_DIRECT);
	TEST_ASSERT(err == 0, "zwave_ctl_add_node failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_NODE_ADDED, D_BY_SIS);

	wait_step(STEP_A_LEAVES);
	err = zwave_ctl_learn_mode(&ctl, ZWAVE_CTL_LEARN_LEAVE);
	TEST_ASSERT(err == 0, "zwave_ctl_learn_mode failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_LEFT, A_SECOND);
	check_role(A_SECOND, true, true);
	check_nodes(BIT(A_SECOND - 1));

	wait_step(STEP_CREATE);
	TEST_ASSERT(zwave_ctl_create_primary(&ctl, ZWAVE_CTL_DIRECT) == -EPERM, "it is that");
	err = zwave_ctl_learn_mode(&ctl, ZWAVE_CTL_LEARN_JOIN);
	TEST_ASSERT(err == 0, "zwave_ctl_learn_mode failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_SUC_CHANGED, B);
	expect(ZWAVE_CTL_EVT_LEARN_DONE, A_CREATED);
	check_role(B, false, false);
	check_nodes(BIT(A_CREATED - 1) | BIT(B - 1) | BIT(C - 1) | BIT(D_BY_SIS - 1));
	/* Without a SIS, it gives out the NodeIDs. */
	expect(ZWAVE_CTL_EVT_SUC_CHANGED, 0);
	check_role(0, true, false);
	err = zwave_ctl_reset(&ctl);
	TEST_ASSERT(err == 0, "zwave_ctl_reset failed (err %d)", err);
	err = zwave_ctl_set_suc(&ctl, A_SECOND, false);
	TEST_ASSERT(err == 0, "zwave_ctl_set_suc failed (err %d)", err);

	wait_step(STEP_SHIFT);
	err = zwave_ctl_shift_primary(&ctl, ZWAVE_CTL_DIRECT);
	TEST_ASSERT(err == 0, "zwave_ctl_shift_primary failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_PRIMARY_SHIFTED, B_SECOND);
	expect(ZWAVE_CTL_EVT_SUC_CHANGED, B_SECOND);
	check_role(B_SECOND, false, true);

	wait_step(STEP_COPY);
	err = zwave_ctl_learn_mode(&ctl, ZWAVE_CTL_LEARN_JOIN);
	TEST_ASSERT(err == 0, "zwave_ctl_learn_mode failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_LEARN_DONE, A_SECOND);
	check_role(B_SECOND, false, true);
	check_nodes(BIT(A_SECOND - 1) | BIT(B_SECOND - 1));

	wait_step(STEP_SHIFT_BACK);
	err = zwave_ctl_learn_mode(&ctl, ZWAVE_CTL_LEARN_JOIN);
	TEST_ASSERT(err == 0, "zwave_ctl_learn_mode failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_LEARN_DONE, A_SECOND);
	check_role(A_SECOND, true, true);
}

/** Controller B: joins the network, helps with it, then runs it. */
static void run_b(void)
{
	int err;
	restart();
	check_role(ZWAVE_CTL_NODE_ID, true, true);

	wait_step(STEP_ADD_B);
	err = zwave_ctl_learn_mode(&ctl, ZWAVE_CTL_LEARN_JOIN);
	TEST_ASSERT(err == 0, "zwave_ctl_learn_mode failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_SUC_CHANGED, A);
	expect(ZWAVE_CTL_EVT_LEARN_DONE, B);
	/* What the controller still has to do is done then. */
	k_sleep(K_SECONDS(1));
	restart();
	TEST_ASSERT(zwave_nwk_node_id(&nwk) == B, "not stored");
	check_role(A, false, false);
	check_nodes(BIT(A - 1) | BIT(B - 1) | BIT(C - 1));
	TEST_ASSERT(zwave_ctl_smart_start(&ctl, true) == -EPERM, "only the primary does it");

	wait_step(STEP_B_ADDS);
	err = zwave_ctl_add_node(&ctl, ZWAVE_CTL_DIRECT);
	TEST_ASSERT(err == 0, "zwave_ctl_add_node failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_NODE_ADDED, D_BY_B);

	wait_step(STEP_B_REMOVES);
	err = zwave_ctl_remove_node(&ctl, ZWAVE_CTL_DIRECT);
	TEST_ASSERT(err == 0, "zwave_ctl_remove_node failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_NODE_REMOVED, D_BY_B);

	wait_step(STEP_UPDATE_ADDED);
	k_sleep(SECOND_PART);
	err = zwave_ctl_request_update(&ctl);
	TEST_ASSERT(err == 0, "zwave_ctl_request_update failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_UPDATED, A);
	TEST_ASSERT(registered_id == D_BY_A, "registered_id is %lld, not D_BY_A",
		    (long long)(registered_id));
	TEST_ASSERT(registered.node.generic == GENERIC_SWITCH_BINARY,
		    "registered.node.generic is %lld, not GENERIC_SWITCH_BINARY",
		    (long long)(registered.node.generic));
	check_nodes(BIT(A - 1) | BIT(B - 1) | BIT(C - 1) | BIT(D_BY_A - 1));

	wait_step(STEP_UPDATE_REMOVED);
	k_sleep(SECOND_PART);
	err = zwave_ctl_request_update(&ctl);
	TEST_ASSERT(err == 0, "zwave_ctl_request_update failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_UPDATED, A);
	TEST_ASSERT(registered_id == D_BY_A, "registered_id is %lld, not D_BY_A",
		    (long long)(registered_id));
	TEST_ASSERT(registered.node.generic == 0, "registered.node.generic is %lld, not 0",
		    (long long)(registered.node.generic));
	check_nodes(BIT(A - 1) | BIT(B - 1) | BIT(C - 1));

	wait_step(STEP_GIVE_SIS);
	expect(ZWAVE_CTL_EVT_SUC_CHANGED, B);
	check_role(B, true, false);

	wait_step(STEP_A_ADDS);
	k_sleep(SETTLE);
	TEST_ASSERT(registered_id == D_BY_SIS, "registered_id is %lld, not D_BY_SIS",
		    (long long)(registered_id));
	check_nodes(BIT(A - 1) | BIT(B - 1) | BIT(C - 1) | BIT(D_BY_SIS - 1));

	wait_step(STEP_A_LEAVES);
	err = zwave_ctl_remove_node(&ctl, ZWAVE_CTL_DIRECT);
	TEST_ASSERT(err == 0, "zwave_ctl_remove_node failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_NODE_REMOVED, A);
	check_nodes(BIT(B - 1) | BIT(C - 1) | BIT(D_BY_SIS - 1));

	wait_step(STEP_CREATE);
	TEST_ASSERT(zwave_ctl_shift_primary(&ctl, ZWAVE_CTL_DIRECT) == -EPERM, "it is the SIS");
	err = zwave_ctl_create_primary(&ctl, ZWAVE_CTL_DIRECT);
	TEST_ASSERT(err == 0, "zwave_ctl_create_primary failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_PRIMARY_SHIFTED, A_CREATED);
	check_role(B, true, false);
	k_sleep(K_SECONDS(1));
	err = zwave_ctl_set_suc(&ctl, B, false);
	TEST_ASSERT(err == 0, "zwave_ctl_set_suc failed (err %d)", err);
	check_role(0, false, false);
	err = zwave_ctl_send_suc_id(&ctl, A_CREATED);
	TEST_ASSERT(err == 0, "zwave_ctl_send_suc_id failed (err %d)", err);
	err = zwave_ctl_reset(&ctl);
	TEST_ASSERT(err == 0, "zwave_ctl_reset failed (err %d)", err);

	wait_step(STEP_SHIFT);
	err = zwave_ctl_learn_mode(&ctl, ZWAVE_CTL_LEARN_JOIN);
	TEST_ASSERT(err == 0, "zwave_ctl_learn_mode failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_LEARN_DONE, B_SECOND);
	check_role(B_SECOND, true, false);
	check_nodes(BIT(A_SECOND - 1) | BIT(B_SECOND - 1));

	wait_step(STEP_COPY);
	err = zwave_ctl_add_node(&ctl, ZWAVE_CTL_DIRECT);
	TEST_ASSERT(err == 0, "zwave_ctl_add_node failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_NODE_ADDED, A_SECOND);

	wait_step(STEP_SHIFT_BACK);
	err = zwave_ctl_set_suc(&ctl, B_SECOND, false);
	TEST_ASSERT(err == 0, "zwave_ctl_set_suc failed (err %d)", err);
	err = zwave_ctl_shift_primary(&ctl, ZWAVE_CTL_DIRECT);
	TEST_ASSERT(err == 0, "zwave_ctl_shift_primary failed (err %d)", err);
	expect(ZWAVE_CTL_EVT_PRIMARY_SHIFTED, A_SECOND);
	expect(ZWAVE_CTL_EVT_SUC_CHANGED, A_SECOND);
	check_role(A_SECOND, false, false);
}

/** Expect a route to a node, direct range here, and whether it is to the SUC. */
static void check_route(uint8_t dst, bool suc)
{
	struct zwave_nwk_routes routes;

	zwave_nwk_get_routes(&nwk, &routes);
	ARRAY_FOR_EACH(routes.dst, i) {
		if (routes.dst[i] == dst) {
			TEST_ASSERT(routes.route[i][0].flags == (ZWAVE_NWK_ROUTE_DEFINED |
								 (suc ? ZWAVE_NWK_ROUTE_SUC : 0)),
				    "routes.route[i][0].flags is %lld, not "
				    "(ZWAVE_NWK_ROUTE_DEFINED | (suc ? ZWAVE_NWK_ROUTE_SUC : 0))",
				    (long long)(routes.route[i][0].flags));
			TEST_ASSERT(routes.route[i][0].hops == 0,
				    "routes.route[i][0].hops is %lld, not 0",
				    (long long)(routes.route[i][0].hops));
			return;
		}
	}
	TEST_FAIL("no route to %u", dst);
}

static void start_end_node(void)
{
	int err;
	static const uint8_t ccs[] = {CC_SWITCH_BINARY};
	static const struct zwave_nwk_node_info info = {
		.generic = GENERIC_SWITCH_BINARY,
		.cmd_classes = ccs,
		.cmd_classes_len = sizeof(ccs),
	};
	static const struct zwave_nwk_cb cb = {0};

	err = zwave_nwk_init(&nwk, radio, &info, &cb);
	TEST_ASSERT(err == 0, "zwave_nwk_init failed (err %d)", err);
	err = zwave_nwk_start(&nwk, 0, ZWAVE_NODE_ID_UNINIT);
	TEST_ASSERT(err == 0, "zwave_nwk_start failed (err %d)", err);
}

/** End node C: stays in the network, and asks the SUC for routes and for help. */
static void run_c(void)
{
	int err;
	static const uint8_t request[] = {CC_PROTOCOL, CMD_STATIC_ROUTE_REQUEST, B, 0, 0, 0, 0};
	static const uint8_t lost[] = {CC_PROTOCOL, CMD_LOST, C};

	start_end_node();
	wait_step(STEP_ADD_C);
	err = zwave_nwk_learn_mode(&nwk, true);
	TEST_ASSERT(err == 0, "zwave_nwk_learn_mode failed (err %d)", err);
	wait_step(STEP_ADD_B);
	TEST_ASSERT(zwave_nwk_node_id(&nwk) == C, "zwave_nwk_node_id(&nwk) is not C");
	check_route(A, true);

	wait_step(STEP_C_ASKS);
	err = zwave_nwk_send(&nwk, A, request, sizeof(request));
	TEST_ASSERT(err == 0, "zwave_nwk_send failed (err %d)", err);
	k_sleep(SECOND_PART);
	check_route(B, false);
	/* Not from memory: B passes the call on to the SUC. */
	zwave_nwk_set_routes(&nwk, &(const struct zwave_nwk_routes){0});
	err = zwave_nwk_send(&nwk, B, lost, sizeof(lost));
	TEST_ASSERT(err == 0, "zwave_nwk_send failed (err %d)", err);
	wait_step(STEP_GIVE_SIS);
	check_route(A, true);
}

/** End node D: joins and leaves again and again. */
static void run_d(void)
{
	int err;
	static const struct {
		enum step step;
		uint8_t node_id;
		uint8_t suc_id;
	} joins[] = {{STEP_B_ADDS, D_BY_B, A},
		     {STEP_UPDATE_ADDED, D_BY_A, A},
		     {STEP_A_ADDS, D_BY_SIS, B}};

	start_end_node();
	ARRAY_FOR_EACH_PTR(joins, j) {
		wait_step(j->step);
		err = zwave_nwk_learn_mode(&nwk, true);
		TEST_ASSERT(err == 0, "zwave_nwk_learn_mode failed (err %d)", err);
		wait_step(j->step + 1);
		TEST_ASSERT(zwave_nwk_node_id(&nwk) == j->node_id,
			    "zwave_nwk_node_id(&nwk) is not j->node_id");
		check_route(j->suc_id, true);
		if (j->step != STEP_A_ADDS) {
			err = zwave_nwk_learn_mode(&nwk, true);
			TEST_ASSERT(err == 0, "zwave_nwk_learn_mode failed (err %d)", err);
			k_sleep(SETTLE);
			TEST_ASSERT(zwave_nwk_node_id(&nwk) == ZWAVE_NODE_ID_UNINIT,
				    "zwave_nwk_node_id(&nwk) is not ZWAVE_NODE_ID_UNINIT");
		}
	}
}

/** Be controller A. */
static void controller_a_main(void)
{
	TEST_START("controller_a");
	run_a();
	wait_step(STEP_END);
	ZWAVE_TEST_PASS_AND_EXIT("controller_a");
}

/** Be controller B. */
static void controller_b_main(void)
{
	TEST_START("controller_b");
	run_b();
	wait_step(STEP_END);
	ZWAVE_TEST_PASS_AND_EXIT("controller_b");
}

/** Be end node C. */
static void node_c_main(void)
{
	TEST_START("node_c");
	run_c();
	wait_step(STEP_END);
	ZWAVE_TEST_PASS_AND_EXIT("node_c");
}

/** Be end node D. */
static void node_d_main(void)
{
	TEST_START("node_d");
	run_d();
	wait_step(STEP_END);
	ZWAVE_TEST_PASS_AND_EXIT("node_d");
}

static const struct bst_test_instance roles_tests[] = {
	{.test_id = "controller_a", .test_main_f = controller_a_main},
	{.test_id = "controller_b", .test_main_f = controller_b_main},
	{.test_id = "node_c", .test_main_f = node_c_main},
	{.test_id = "node_d", .test_main_f = node_d_main},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_roles_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, roles_tests);
}

bst_test_install_t test_installers[] = {
	test_roles_install,
	NULL,
};

int main(void)
{
	bst_main();

	return 0;
}
