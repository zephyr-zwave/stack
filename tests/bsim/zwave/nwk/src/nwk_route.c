/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Tests of routes.
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include "zwave_test.h"
#include <zephyr/zwave/nwk.h>
#include "nwk_internal.h"
#include "zwave_radio_remote.h"

#include "nwk_common.h"

/**
 * 5011 3.19 and 3.20: what a source and a repeater send to a node that is off. C is the source,
 * B the repeater, and NodeID 4 the node that does not answer; the controller listens in.
 */
static void route_retries(bool ch3)
{
	static const uint8_t nop[] = {ZWAVE_CC_NO_OPERATION};
	const uint8_t arr[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_RETURN_ROUTE, 4, 0x01, NODE_B, 0, 0, 0, 0x10};

	include_b();
	TEST_ASSERT(ctl_send(NODE_C, arr, sizeof(arr), true) == 0, "route not taken");
	k_sleep(SETTLE);
	zwave_mac_set_promiscuous(&ctl, true);
	ctl_log_len = 0;
	TEST_ASSERT(zwave_nwk_send(&nwk_c, 4, nop, sizeof(nop)) != 0, "delivered to no node");
	k_sleep(SETTLE);
	zwave_mac_set_promiscuous(&ctl, false);

	/* Three direct attempts with one number, then the routed frame with another. */
	TEST_ASSERT(ctl_log_len > 7, "%zu frames", ctl_log_len);
	for (int i = 0; i < 3; i++) {
		const struct zwave_mac_frame *f = &ctl_log[i].f;

		TEST_ASSERT(f->src == NODE_C && f->dst == 4 && !f->routed && f->ack_req, "%d", i);
		TEST_ASSERT(f->seq == ctl_log[0].f.seq, "%d: sequence number %u", i, f->seq);
	}
	/* From the source once, as the repeater sending it on tells; from the repeater 3 times. */
	for (int i = 3; i < 7; i++) {
		const struct zwave_mac_frame *f = &ctl_log[i].f;
		struct zwave_nwk_rhdr h;
		int len = zwave_nwk_rhdr_decode(f->payload, f->payload_len, ch3, &h);

		TEST_ASSERT(f->routed && f->src == NODE_C && f->dst == 4 && !f->ack_req, "%d", i);
		TEST_ASSERT(len > 0 && !h.reply && h.repeaters == 1, "%d: header", i);
		TEST_ASSERT(h.hops == (i > 3), "%d: Hops %u", i, h.hops);
		TEST_ASSERT(f->payload_len == len + sizeof(nop), "%d: DLPDU", i);
		TEST_ASSERT(f->seq == ctl_log[3].f.seq && f->seq != ctl_log[0].f.seq,
			    "%d: sequence number %u", i, f->seq);
	}
	/* Then the Routed Error, so no fourth time. */
	TEST_ASSERT(ctl_log[7].f.routed && ctl_log[7].f.src == 4, "no Routed Error");
}

static void test_route_retries(void)
{
	TEST_START("route_retries");
	before();
	route_retries(false);
	after();
	ZWAVE_TEST_PASS_AND_EXIT("route_retries");
}

static void test_route_retries_ch3(void)
{
	TEST_START("route_retries_ch3");
	before();
	after();
	start_nodes(ZWAVE_RADIO_REGION_JP);
	ctl_channel = 0;
	ctl_rate = ZWAVE_RADIO_RATE_R3;
	route_retries(true);
	after();
	ZWAVE_TEST_PASS_AND_EXIT("route_retries_ch3");
}

/**
 * 5006 4.3.2.12 and 4.5.1.1: an end node out of the controller's range reaches it over its
 * assigned return route once direct transmission fails.
 */
static void test_return_route(void)
{
	TEST_START("return_route");
	before();

	/* Route 0 to the controller over node B, 40 kbit/s destination. */
	const uint8_t arr[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_RETURN_ROUTE, CTL, 0x01, NODE_B, 0, 0, 0, 0x10};
	const struct zwave_nwk_rhdr ack = {
		.r_ack = true, .reply = true, .repeaters = 1, .hops = 0, .repeater = {NODE_B}};
	const struct zwave_nwk_route *route;
	const struct logged *l = NULL;
	struct zwave_nwk_rhdr h;
	int hlen = 0;
	int acks = 0;

	include_b();
	TEST_ASSERT(ctl_send(NODE_C, arr, sizeof(arr), true) == 0,
		    "ctl_send(NODE_C, arr, sizeof(arr), true) is not 0");
	k_sleep(SETTLE);
	route = zwave_nwk_return_route(&nwk_c, CTL, 0);
	TEST_ASSERT(route != NULL, "route is NULL");
	TEST_ASSERT(route->hops == 1, "route->hops is %lld, not 1", (long long)(route->hops));
	TEST_ASSERT(route->repeaters[0] == NODE_B, "route->repeaters[0] is %lld, not NODE_B",
		    (long long)(route->repeaters[0]));

	zwave_radio_remote_block(radio_a, radio_c, true);
	send_start();

	/* Direct attempts fail; wait for the routed frame repeated by B. */
	for (int i = 0; i < 20 && l == NULL; i++) {
		k_sleep(K_MSEC(50));
		for (size_t j = 0; j < ctl_log_len; j++) {
			if (ctl_log[j].f.routed && ctl_log[j].f.src == NODE_C) {
				l = &ctl_log[j];
			}
		}
	}
	TEST_ASSERT(l != NULL, "no routed frame from C");
	hlen = zwave_nwk_rhdr_decode(l->f.payload, l->f.payload_len, false, &h);
	TEST_ASSERT(hlen > 0, "hlen is %lld, not above 0", (long long)(hlen));
	TEST_ASSERT(h.hops == h.repeaters, "not from the last repeater");
	TEST_ASSERT(memcmp(&l->f.payload[hlen], route_report, sizeof(route_report)) == 0,
		    "&l->f.payload[hlen] differs from route_report");

	/* Listen in on C, which acknowledges the Routed Acknowledgement to the repeater, once. */
	zwave_radio_remote_block(radio_a, radio_c, false);
	zwave_mac_set_promiscuous(&ctl, true);
	ctl_log_len = 0;
	ctl_send_routed(NODE_C, &ack, NULL, 0);
	TEST_ASSERT(k_thread_join(&send_thread, K_SECONDS(2)) == 0,
		    "k_thread_join(&send_thread, K_SECONDS(2)) is not 0");
	k_sleep(SETTLE);
	zwave_mac_set_promiscuous(&ctl, false);
	TEST_ASSERT(send_result == 0, "send_result is %lld, not 0", (long long)(send_result));
	for (size_t j = 0; j < ctl_log_len; j++) {
		if (ctl_log[j].f.header_type == ZWAVE_MAC_HDR_ACK) {
			TEST_ASSERT(ctl_log[j].f.src == NODE_C,
				    "ctl_log[j].f.src is %lld, not NODE_C",
				    (long long)(ctl_log[j].f.src));
			TEST_ASSERT(ctl_log[j].f.dst == NODE_B,
				    "ctl_log[j].f.dst is %lld, not NODE_B",
				    (long long)(ctl_log[j].f.dst));
			acks++;
		}
	}
	TEST_ASSERT(acks == 1, "acks is %lld, not 1", (long long)(acks));

	after();
	ZWAVE_TEST_PASS_AND_EXIT("return_route");
}

/**
 * 5012 3.43.2 and 3.37.3: a return route command may leave out the unused Repeater fields, and
 * one for the SUC with NodeID 0 erases that route only.
 */
static void test_return_route_forms(void)
{
	TEST_START("return_route_forms");
	before();

	const uint8_t brief[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_RETURN_ROUTE, CTL, 0x01,
				 NODE_B};
	const uint8_t cut[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_RETURN_ROUTE, CTL, 0x12, NODE_B};
	uint8_t suc[] = {ZWAVE_CC_PROTOCOL,
			 ZWAVE_CMD_ASSIGN_SUC_RETURN_ROUTE,
			 CTL,
			 0x01,
			 NODE_B,
			 0,
			 0,
			 0,
			 0x10};
	const struct zwave_nwk_route *route;

	TEST_ASSERT(ctl_send(NODE_C, brief, sizeof(brief), true) == 0,
		    "ctl_send(NODE_C, brief, sizeof(brief), true) is not 0");
	TEST_ASSERT(ctl_send(NODE_C, cut, sizeof(cut), true) == 0,
		    "ctl_send(NODE_C, cut, sizeof(cut), true) is not 0");
	k_sleep(SETTLE);
	route = zwave_nwk_return_route(&nwk_c, CTL, 0);
	TEST_ASSERT(route != NULL, "route is NULL");
	TEST_ASSERT(route->hops == 1, "route->hops is %lld, not 1", (long long)(route->hops));
	TEST_ASSERT(route->repeaters[0] == NODE_B, "route->repeaters[0] is %lld, not NODE_B",
		    (long long)(route->repeaters[0]));
	TEST_ASSERT(zwave_nwk_return_route(&nwk_c, CTL, 1) == NULL, "a repeater is missing");

	TEST_ASSERT(ctl_send(NODE_C, suc, sizeof(suc), true) == 0,
		    "ctl_send(NODE_C, suc, sizeof(suc), true) is not 0");
	suc[3] = 0x11;
	TEST_ASSERT(ctl_send(NODE_C, suc, sizeof(suc), true) == 0,
		    "ctl_send(NODE_C, suc, sizeof(suc), true) is not 0");
	suc[2] = 0;
	suc[3] = 0x10;
	TEST_ASSERT(ctl_send(NODE_C, suc, sizeof(suc), true) == 0,
		    "ctl_send(NODE_C, suc, sizeof(suc), true) is not 0");
	k_sleep(SETTLE);
	TEST_ASSERT(zwave_nwk_return_route(&nwk_c, CTL, 0) != NULL,
		    "zwave_nwk_return_route(&nwk_c, CTL, 0) is NULL");
	TEST_ASSERT(zwave_nwk_return_route(&nwk_c, CTL, 1) == NULL, "not erased");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("return_route_forms");
}

/** The first frame at the controller from node C since @ref ctl_log_len was reset, or NULL. */
static const struct logged *first_from_c(void)
{
	for (size_t i = 0; i < ctl_log_len; i++) {
		if (ctl_log[i].f.src == NODE_C && ctl_log[i].f.payload_len != 0) {
			return &ctl_log[i];
		}
	}

	return NULL;
}

/**
 * 5006 4.3.2.31, 4.3.2.32 and 4.5.1.2: an end node tries its priority route first, though the
 * controller is in direct range; a Route Number not assigned changes nothing.
 */
static void test_priority_route(void)
{
	TEST_START("priority_route");
	before();

	/* Routes 0, direct range, and 1, over node B. */
	const uint8_t direct[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_SUC_RETURN_ROUTE, CTL, 0x00, 0, 0, 0, 0, 0x10};
	const uint8_t over_b[] = {ZWAVE_CC_PROTOCOL,
				  ZWAVE_CMD_ASSIGN_SUC_RETURN_ROUTE,
				  CTL,
				  0x11,
				  NODE_B,
				  0,
				  0,
				  0,
				  0x10};
	uint8_t priority[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_SUC_RETURN_ROUTE_PRIORITY, CTL,
			      2};
	const struct zwave_nwk_rhdr ack = {
		.r_ack = true, .reply = true, .repeaters = 1, .hops = 0, .repeater = {NODE_B}};
	const struct logged *l;

	include_b();
	TEST_ASSERT(ctl_send(NODE_C, direct, sizeof(direct), true) == 0,
		    "ctl_send(NODE_C, direct, sizeof(direct), true) is not 0");
	TEST_ASSERT(ctl_send(NODE_C, over_b, sizeof(over_b), true) == 0,
		    "ctl_send(NODE_C, over_b, sizeof(over_b), true) is not 0");
	TEST_ASSERT(ctl_send(NODE_C, priority, sizeof(priority), true) == 0,
		    "ctl_send(NODE_C, priority, sizeof(priority), true) is not 0");
	k_sleep(SETTLE);

	/* Route 2 was never assigned. */
	send_start();
	TEST_ASSERT(k_thread_join(&send_thread, K_SECONDS(2)) == 0,
		    "k_thread_join(&send_thread, K_SECONDS(2)) is not 0");
	TEST_ASSERT(send_result == 0, "send_result is %lld, not 0", (long long)(send_result));
	l = first_from_c();
	TEST_ASSERT(l != NULL, "l is NULL");
	TEST_ASSERT(!l->f.routed, "an undefined route became the priority route");

	priority[3] = 1;
	TEST_ASSERT(ctl_send(NODE_C, priority, sizeof(priority), true) == 0,
		    "ctl_send(NODE_C, priority, sizeof(priority), true) is not 0");
	k_sleep(SETTLE);
	send_start();
	l = NULL;
	for (int i = 0; i < 20 && l == NULL; i++) {
		k_sleep(K_MSEC(10));
		l = first_from_c();
	}
	TEST_ASSERT(l != NULL, "l is NULL");
	TEST_ASSERT(l->f.routed, "the priority route was not tried first");
	k_sleep(K_MSEC(50));
	ctl_send_routed(NODE_C, &ack, NULL, 0);
	TEST_ASSERT(k_thread_join(&send_thread, K_SECONDS(2)) == 0,
		    "k_thread_join(&send_thread, K_SECONDS(2)) is not 0");
	TEST_ASSERT(send_result == 0, "send_result is %lld, not 0", (long long)(send_result));

	/* The priority moves to route 0. */
	priority[3] = 0;
	TEST_ASSERT(ctl_send(NODE_C, priority, sizeof(priority), true) == 0,
		    "ctl_send(NODE_C, priority, sizeof(priority), true) is not 0");
	k_sleep(SETTLE);
	send_start();
	TEST_ASSERT(k_thread_join(&send_thread, K_SECONDS(2)) == 0,
		    "k_thread_join(&send_thread, K_SECONDS(2)) is not 0");
	l = first_from_c();
	TEST_ASSERT(l != NULL, "l is NULL");
	TEST_ASSERT(!l->f.routed, "the old priority route is still first");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("priority_route");
}

/** 5006 4.3.2.22.3: a Lost Command goes on to the SUC once that is known, else nowhere. */
static void test_lost(void)
{
	int err;
	TEST_START("lost");
	before();

	const uint8_t arr[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_SUC_RETURN_ROUTE, CTL, 0x00, 0, 0, 0, 0, 0x10};
	const uint8_t lost[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_LOST, NODE_B};
	const struct logged *l;

	include_b();
	ctl_log_len = 0;
	err = zwave_nwk_send(&nwk_b, NODE_C, lost, sizeof(lost));
	TEST_ASSERT(err == 0, "zwave_nwk_send failed (err %d)", err);
	k_sleep(SETTLE);
	TEST_ASSERT(first_from_c() == NULL, "forwarded without a SUC");

	TEST_ASSERT(ctl_send(NODE_C, arr, sizeof(arr), true) == 0,
		    "ctl_send(NODE_C, arr, sizeof(arr), true) is not 0");
	k_sleep(SETTLE);
	ctl_log_len = 0;
	err = zwave_nwk_send(&nwk_b, NODE_C, lost, sizeof(lost));
	TEST_ASSERT(err == 0, "zwave_nwk_send failed (err %d)", err);
	k_sleep(SETTLE);
	l = first_from_c();
	TEST_ASSERT(l != NULL, "not forwarded to the SUC");
	TEST_ASSERT(l->f.dst == CTL, "l->f.dst is %lld, not CTL", (long long)(l->f.dst));
	TEST_ASSERT(memcmp(l->f.payload, lost, sizeof(lost)) == 0,
		    "l->f.payload differs from lost");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("lost");
}

/** The return route command @p cmd: Route Number 0 to @p dst in direct range, for node C. */
static void assign_direct(uint8_t cmd, uint8_t dst)
{
	const uint8_t arr[] = {ZWAVE_CC_PROTOCOL, cmd, dst, 0x00, 0, 0, 0, 0, 0x10};

	TEST_ASSERT(ctl_send(NODE_C, arr, sizeof(arr), true) == 0,
		    "ctl_send(NODE_C, arr, sizeof(arr), true) is not 0");
	k_sleep(SETTLE);
}

/** Have node B send a Lost Command to node C, and check that it goes on to the controller. */
static void check_lost_to_ctl(void)
{
	int err;
	const uint8_t lost[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_LOST, NODE_B};
	const struct logged *l;

	ctl_log_len = 0;
	err = zwave_nwk_send(&nwk_b, NODE_C, lost, sizeof(lost));
	TEST_ASSERT(err == 0, "zwave_nwk_send failed (err %d)", err);
	k_sleep(SETTLE);
	l = first_from_c();
	TEST_ASSERT(l != NULL, "the SUC is forgotten");
	TEST_ASSERT(l->f.dst == CTL, "l->f.dst is %lld, not CTL", (long long)(l->f.dst));
}

/**
 * 5006 4.3.2.20.3 and 4.5.9.5: the SUC stays known when other destinations overfill the table,
 * when an application's return route replaces its routes, and until another one is assigned.
 */
static void test_suc_kept(void)
{
	TEST_START("suc_kept");
	before();

	/** A destination not in the network; so are those after it. */
	const uint8_t other = 100;

	include_b();
	assign_direct(ZWAVE_CMD_ASSIGN_SUC_RETURN_ROUTE, CTL);
	for (int i = 0; i <= CONFIG_ZWAVE_NWK_RETURN_ROUTE_DESTS; i++) {
		assign_direct(ZWAVE_CMD_ASSIGN_RETURN_ROUTE, other + i);
	}
	check_lost_to_ctl();

	assign_direct(ZWAVE_CMD_ASSIGN_RETURN_ROUTE, CTL);
	check_lost_to_ctl();

	/* The SUC changes and changes back: the one between is not taken for the SUC any more. */
	assign_direct(ZWAVE_CMD_ASSIGN_SUC_RETURN_ROUTE, other);
	assign_direct(ZWAVE_CMD_ASSIGN_SUC_RETURN_ROUTE, CTL);
	check_lost_to_ctl();

	after();
	ZWAVE_TEST_PASS_AND_EXIT("suc_kept");
}

/** Send from C to the controller, which acknowledges by itself; returns the time it took. */
static int64_t send_direct_c(void)
{
	int err;
	const int64_t start = k_uptime_get();

	ctl_log_len = 0;
	err = zwave_nwk_send(&nwk_c, CTL, route_report, sizeof(route_report));
	TEST_ASSERT(err == 0, "zwave_nwk_send failed (err %d)", err);
	TEST_ASSERT(ctl_log_len == 1, "ctl_log_len is %lld, not 1", (long long)(ctl_log_len));

	return k_uptime_get() - start;
}

/** A 100 kbit/s frame that gets no ACK goes at 40 kbit/s, marked so (G.9959 8.1.3.3.4). */
static void test_slower_direct(void)
{
	TEST_START("slower_direct");
	before();

	const uint8_t nop[] = {ZWAVE_CC_NO_OPERATION};
	int64_t first;

	ctl_channel = EU_CH_R3;
	ctl_rate = ZWAVE_RADIO_RATE_R3;
	TEST_ASSERT(ctl_send(NODE_C, nop, sizeof(nop), true) == 0,
		    "ctl_send(NODE_C, nop, sizeof(nop), true) is not 0");
	k_sleep(SETTLE);
	(void)send_direct_c();
	TEST_ASSERT(ctl_log[0].f.rate == ZWAVE_RADIO_RATE_R3,
		    "ctl_log[0].f.rate is %lld, not ZWAVE_RADIO_RATE_R3",
		    (long long)(ctl_log[0].f.rate));
	TEST_ASSERT(!ctl_log[0].f.speed_modified, "ctl_log[0].f.speed_modified is true");

	zwave_radio_remote_set_deaf(radio_a, BIT(ZWAVE_RADIO_RATE_R3));
	first = send_direct_c();
	TEST_ASSERT(ctl_log[0].f.rate == ZWAVE_RADIO_RATE_R2,
		    "ctl_log[0].f.rate is %lld, not ZWAVE_RADIO_RATE_R2",
		    (long long)(ctl_log[0].f.rate));
	TEST_ASSERT(ctl_log[0].f.speed_modified, "ctl_log[0].f.speed_modified is false");

	/* Remembered: at once at that rate. */
	TEST_ASSERT(send_direct_c() < first / 2, "100 kbit/s tried again");
	TEST_ASSERT(ctl_log[0].f.rate == ZWAVE_RADIO_RATE_R2,
		    "ctl_log[0].f.rate is %lld, not ZWAVE_RADIO_RATE_R2",
		    (long long)(ctl_log[0].f.rate));
	TEST_ASSERT(ctl_log[0].f.speed_modified, "ctl_log[0].f.speed_modified is false");

	/* Until the node is heard at 100 kbit/s again. */
	zwave_radio_remote_set_deaf(radio_a, 0);
	TEST_ASSERT(ctl_send(NODE_C, nop, sizeof(nop), true) == 0,
		    "ctl_send(NODE_C, nop, sizeof(nop), true) is not 0");
	k_sleep(SETTLE);
	(void)send_direct_c();
	TEST_ASSERT(ctl_log[0].f.rate == ZWAVE_RADIO_RATE_R3,
		    "ctl_log[0].f.rate is %lld, not ZWAVE_RADIO_RATE_R3",
		    (long long)(ctl_log[0].f.rate));
	TEST_ASSERT(!ctl_log[0].f.speed_modified, "ctl_log[0].f.speed_modified is true");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("slower_direct");
}

/** Send from C over B and acknowledge it at 40 kbit/s; returns the time until it arrived. */
static int64_t send_routed_c(void)
{
	const struct zwave_nwk_rhdr ack = {
		.r_ack = true, .reply = true, .repeaters = 1, .hops = 0, .repeater = {NODE_B}};
	const struct logged *l = NULL;
	const int64_t start = k_uptime_get();
	int64_t took;

	send_start();
	for (int i = 0; i < 300 && l == NULL; i++) {
		k_sleep(K_MSEC(10));
		l = ctl_find_routed(NODE_C);
	}
	took = k_uptime_get() - start;
	TEST_ASSERT(l != NULL, "no routed frame from C");
	TEST_ASSERT(l->f.rate == ZWAVE_RADIO_RATE_R2, "l->f.rate is %lld, not ZWAVE_RADIO_RATE_R2",
		    (long long)(l->f.rate));
	ctl_send_routed(NODE_C, &ack, NULL, 0);
	TEST_ASSERT(k_thread_join(&send_thread, K_SECONDS(4)) == 0,
		    "k_thread_join(&send_thread, K_SECONDS(4)) is not 0");
	TEST_ASSERT(send_result == 0, "send_result is %lld, not 0", (long long)(send_result));

	return took;
}

/** A route whose last hop needs 40 kbit/s, though its first hop was heard at 100. */
static void test_slower_route(void)
{
	TEST_START("slower_route");
	before();

	const uint8_t arr[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_RETURN_ROUTE, CTL, 0x01, NODE_B, 0, 0, 0, 0x10};
	int64_t took;

	include_b();
	TEST_ASSERT(ctl_send(NODE_C, arr, sizeof(arr), true) == 0,
		    "ctl_send(NODE_C, arr, sizeof(arr), true) is not 0");
	k_sleep(SETTLE);
	nwk_c.last_rate[NODE_B] = ZWAVE_RADIO_RATE_R3 + 1;
	zwave_radio_remote_block(radio_a, radio_c, true);
	zwave_radio_remote_set_deaf(radio_a, BIT(ZWAVE_RADIO_RATE_R3));
	(void)send_routed_c();

	/* The route is tried first now, at the data rate it worked at. */
	nwk_c.last_rate[NODE_B] = ZWAVE_RADIO_RATE_R3 + 1;
	took = send_routed_c();
	TEST_ASSERT(took <= 60, "tried something else first: %lld ms", took);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("slower_route");
}

static const struct bst_test_instance nwk_route_tests[] = {
	{.test_id = "return_route", .test_main_f = test_return_route},
	{.test_id = "route_retries", .test_main_f = test_route_retries},
	{.test_id = "route_retries_ch3", .test_main_f = test_route_retries_ch3},
	{.test_id = "return_route_forms", .test_main_f = test_return_route_forms},
	{.test_id = "priority_route", .test_main_f = test_priority_route},
	{.test_id = "lost", .test_main_f = test_lost},
	{.test_id = "suc_kept", .test_main_f = test_suc_kept},
	{.test_id = "slower_direct", .test_main_f = test_slower_direct},
	{.test_id = "slower_route", .test_main_f = test_slower_route},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_nwk_route_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, nwk_route_tests);
}
