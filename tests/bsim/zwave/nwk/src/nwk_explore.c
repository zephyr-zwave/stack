/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Tests of Explore Frames.
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include "zwave_test.h"
#include <zephyr/zwave/nwk.h>
#include "nwk_internal.h"
#include "zwave_radio_remote.h"

#include "nwk_common.h"

/** 5006 Tables 4.14 to 4.21: Explore Frame headers, and those that make no sense. */
static void test_explore_header(void)
{
	int err;
	TEST_START("explore_header");
	before();

	const struct zwave_nwk_ehdr h = {.cmd = ZWAVE_NWK_EXPLORE_NORMAL,
					 .interval_ms = EXPLORE_INTERVAL,
					 .ttl = 3,
					 .repeaters = 1,
					 .repeater = {NODE_C}};
	const uint8_t raw[] = {0x20, 0x00, 0xfa, 0x31, NODE_C, 0, 0, 0};
	const uint8_t result[] = {0x22, 0x07, 0x00, 0x31,   NODE_C, 0, 0, 0,
				  CTL,  0x05, 0x31, NODE_C, 0,      0, 0, 0};
	uint8_t buf[sizeof(raw)];
	struct zwave_nwk_ehdr d;

	zwave_nwk_ehdr_encode(&h, buf);
	TEST_ASSERT(memcmp(buf, raw, sizeof(raw)) == 0, "buf differs from raw");
	err = zwave_nwk_ehdr_decode(raw, sizeof(raw), &d);
	TEST_ASSERT(err == 0, "zwave_nwk_ehdr_decode failed (err %d)", err);
	TEST_ASSERT(d.ttl == 3, "d.ttl is %lld, not 3", (long long)(d.ttl));
	TEST_ASSERT(d.repeaters == 1, "d.repeaters is %lld, not 1", (long long)(d.repeaters));
	TEST_ASSERT(d.repeater[0] == NODE_C, "d.repeater[0] is %lld, not NODE_C",
		    (long long)(d.repeater[0]));
	TEST_ASSERT(zwave_nwk_ehdr_decode(raw, sizeof(raw) - 1, &d) == -EBADMSG, "short");

	err = zwave_nwk_ehdr_decode(result, sizeof(result), &d);
	TEST_ASSERT(err == 0, "zwave_nwk_ehdr_decode failed (err %d)", err);
	TEST_ASSERT(d.result, "d.result is false");
	TEST_ASSERT(zwave_nwk_ehdr_decode(result, ZWAVE_NWK_EHDR_LEN + 6, &d) == -EBADMSG,
		    "short Search Result");

	buf[0] = 0x40;
	TEST_ASSERT(zwave_nwk_ehdr_decode(buf, sizeof(buf), &d) == -EBADMSG, "Version 2");
	buf[0] = 0x23;
	TEST_ASSERT(zwave_nwk_ehdr_decode(buf, sizeof(buf), &d) == -EBADMSG, "Command 3");
	buf[0] = 0x21;
	TEST_ASSERT(zwave_nwk_ehdr_decode(buf, sizeof(buf), &d) == -EBADMSG, "no Network HomeID");
	buf[0] = 0x20;
	buf[1] = 0x04;
	TEST_ASSERT(zwave_nwk_ehdr_decode(buf, sizeof(buf), &d) == -EBADMSG, "Normal with Stop");
	buf[1] = 0x00;
	buf[3] = 0x35;
	TEST_ASSERT(zwave_nwk_ehdr_decode(buf, sizeof(buf), &d) == -EBADMSG, "5 repeaters");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("explore_header");
}

/** 5006 4.5.1.8: the destination takes an Explore Frame once and returns the route it took. */
static void test_explore_destination(void)
{
	TEST_START("explore_destination");
	before();

	const uint8_t basic_set[] = {0x20, 0x01, 0xff};
	const uint8_t want[] = {CTL, 5, 0x31, NODE_NONE, 0, 0, 0};
	struct zwave_nwk_ehdr sent = normal;
	const struct logged *l;
	struct zwave_nwk_ehdr h;
	int count;

	sent.ttl = 3;
	sent.repeaters = 1;
	sent.repeater[0] = NODE_NONE;
	ctl_send_explore(NODE_C, 5, &sent, basic_set, sizeof(basic_set));
	ctl_send_explore(NODE_C, 5, &sent, basic_set, sizeof(basic_set));
	k_sleep(EXPLORE_SETTLE);

	TEST_ASSERT(app_c_count == 1, "app_c_count is %lld, not 1", (long long)(app_c_count));
	TEST_ASSERT(memcmp(app_c.data, basic_set, sizeof(basic_set)) == 0,
		    "app_c.data differs from basic_set");
	l = ctl_find_explore(ZWAVE_NWK_EXPLORE_RESULT, &h, &count);
	TEST_ASSERT(l != NULL, "no Search Result");
	TEST_ASSERT(count == 1, "count is %lld, not 1", (long long)(count));
	TEST_ASSERT(l->f.src == NODE_C, "l->f.src is %lld, not NODE_C", (long long)(l->f.src));
	TEST_ASSERT(l->f.dst == CTL, "l->f.dst is %lld, not CTL", (long long)(l->f.dst));
	TEST_ASSERT(!l->f.ack_req, "l->f.ack_req is true");
	TEST_ASSERT(h.ttl == 3, "h.ttl is %lld, not 3", (long long)(h.ttl));
	TEST_ASSERT(h.repeaters == 1, "h.repeaters is %lld, not 1", (long long)(h.repeaters));
	TEST_ASSERT(h.repeater[0] == NODE_NONE, "h.repeater[0] is %lld, not NODE_NONE",
		    (long long)(h.repeater[0]));
	TEST_ASSERT(h.interval_ms == 0, "h.interval_ms is %lld, not 0", (long long)(h.interval_ms));
	TEST_ASSERT(memcmp(&l->f.payload[ZWAVE_NWK_EHDR_LEN], want, sizeof(want)) == 0,
		    "&l->f.payload[ZWAVE_NWK_EHDR_LEN] differs from want");
	TEST_ASSERT(ctl_find_explore(ZWAVE_NWK_EXPLORE_NORMAL, &h, NULL) == NULL, "repeated");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("explore_destination");
}

/** 5006 4.2.3.1.4 to 4.2.3.1.7: repeating Normal Explore Frames, and what stops it. */
static void test_explore_repeat(void)
{
	TEST_START("explore_repeat");
	before();

	const uint8_t basic_set[] = {0x20, 0x01, 0xff};
	const uint8_t result[ZWAVE_NWK_RESULT_LEN] = {CTL, 3, 0x31, NODE_C};
	const struct zwave_nwk_ehdr stop = {
		.cmd = ZWAVE_NWK_EXPLORE_RESULT, .result = true, .ttl = ZWAVE_NWK_EXPLORE_TTL};
	struct zwave_nwk_ehdr sent = normal;
	const struct logged *l;
	struct zwave_nwk_ehdr h;
	int count;

	/* For another node: repeated once, not delivered. */
	ctl_send_explore(NODE_NONE, 1, &normal, basic_set, sizeof(basic_set));
	ctl_send_explore(NODE_NONE, 1, &normal, basic_set, sizeof(basic_set));
	k_sleep(EXPLORE_SETTLE);
	TEST_ASSERT(app_c_count == 0, "app_c_count is %lld, not 0", (long long)(app_c_count));
	l = ctl_find_explore(ZWAVE_NWK_EXPLORE_NORMAL, &h, &count);
	TEST_ASSERT(l != NULL, "not repeated");
	TEST_ASSERT(count == 1, "count is %lld, not 1", (long long)(count));
	TEST_ASSERT(l->f.src == CTL, "l->f.src is %lld, not CTL", (long long)(l->f.src));
	TEST_ASSERT(l->f.dst == NODE_NONE, "l->f.dst is %lld, not NODE_NONE",
		    (long long)(l->f.dst));
	TEST_ASSERT(l->f.seq == 1, "l->f.seq is %lld, not 1", (long long)(l->f.seq));
	TEST_ASSERT(h.ttl == 3, "h.ttl is %lld, not 3", (long long)(h.ttl));
	TEST_ASSERT(h.repeaters == 1, "h.repeaters is %lld, not 1", (long long)(h.repeaters));
	TEST_ASSERT(h.repeater[0] == NODE_C, "h.repeater[0] is %lld, not NODE_C",
		    (long long)(h.repeater[0]));
	TEST_ASSERT(memcmp(&l->f.payload[ZWAVE_NWK_EHDR_LEN], basic_set, sizeof(basic_set)) == 0,
		    "&l->f.payload[ZWAVE_NWK_EHDR_LEN] differs from basic_set");

	/* Broadcast: repeated and delivered, without a Search Result. */
	ctl_log_len = 0;
	ctl_send_explore(ZWAVE_NODE_ID_BROADCAST, 2, &normal, basic_set, sizeof(basic_set));
	k_sleep(EXPLORE_SETTLE);
	TEST_ASSERT(app_c_count == 1, "app_c_count is %lld, not 1", (long long)(app_c_count));
	TEST_ASSERT(ctl_find_explore(ZWAVE_NWK_EXPLORE_NORMAL, &h, NULL) != NULL,
		    "ctl_find_explore(ZWAVE_NWK_EXPLORE_NORMAL, &h, NULL) is NULL");
	TEST_ASSERT(ctl_find_explore(ZWAVE_NWK_EXPLORE_RESULT, &h, NULL) == NULL,
		    "ctl_find_explore(ZWAVE_NWK_EXPLORE_RESULT, &h, NULL) is not NULL");

	/* TTL 0: not repeated. */
	ctl_log_len = 0;
	sent.ttl = 0;
	ctl_send_explore(NODE_NONE, 3, &sent, basic_set, sizeof(basic_set));
	k_sleep(EXPLORE_SETTLE);
	TEST_ASSERT(ctl_find_explore(ZWAVE_NWK_EXPLORE_NORMAL, &h, NULL) == NULL,
		    "repeated at TTL 0");

	/* Stop: not repeated either; the second repeater waits 50 ms at least. */
	sent.ttl = 3;
	sent.repeaters = 1;
	sent.repeater[0] = NODE_NONE;
	ctl_send_explore(NODE_NONE, 4, &sent, basic_set, sizeof(basic_set));
	ctl_send_explore(NODE_NONE, 5, &stop, result, sizeof(result));
	k_sleep(EXPLORE_SETTLE);
	TEST_ASSERT(ctl_find_explore(ZWAVE_NWK_EXPLORE_NORMAL, &h, NULL) == NULL, "not stopped");
	TEST_ASSERT(ctl_find_explore(ZWAVE_NWK_EXPLORE_RESULT, &h, NULL) == NULL, "no route left");

	/* A Search Result this node is the last repeater of: on at once. */
	sent = stop;
	sent.ttl = 3;
	sent.repeaters = 1;
	sent.repeater[0] = NODE_C;
	ctl_send_explore(NODE_NONE, 6, &sent, result, sizeof(result));
	k_sleep(K_MSEC(50));
	l = ctl_find_explore(ZWAVE_NWK_EXPLORE_RESULT, &h, NULL);
	TEST_ASSERT(l != NULL, "Search Result not repeated");
	TEST_ASSERT(h.ttl == ZWAVE_NWK_EXPLORE_TTL, "h.ttl is %lld, not ZWAVE_NWK_EXPLORE_TTL",
		    (long long)(h.ttl));
	TEST_ASSERT(h.repeaters == 0, "h.repeaters is %lld, not 0", (long long)(h.repeaters));
	TEST_ASSERT(h.repeater[0] == NODE_C, "h.repeater[0] is %lld, not NODE_C",
		    (long long)(h.repeater[0]));
	TEST_ASSERT(memcmp(&l->f.payload[ZWAVE_NWK_EHDR_LEN], result, sizeof(result)) == 0,
		    "&l->f.payload[ZWAVE_NWK_EHDR_LEN] differs from result");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("explore_repeat");
}

/** 5006 4.2.3.1.6: Explore Frames that come close together are all repeated. */
static void test_explore_repeat_several(void)
{
	TEST_START("explore_repeat_several");
	before();

	const uint8_t basic_set[] = {0x20, 0x01, 0xff};
	const int frames = 4;
	struct zwave_nwk_ehdr sent = normal;
	struct zwave_nwk_ehdr h;
	int count;

	/* The fourth repeater waits 450 ms at least: they all wait at once. */
	sent.ttl = 1;
	sent.repeaters = 3;
	for (int i = 0; i < sent.repeaters; i++) {
		sent.repeater[i] = NODE_NONE + i;
	}
	for (int i = 0; i < frames; i++) {
		ctl_send_explore(NODE_NONE, i + 1, &sent, basic_set, sizeof(basic_set));
	}
	k_sleep(EXPLORE_SETTLE);
	(void)ctl_find_explore(ZWAVE_NWK_EXPLORE_NORMAL, &h, &count);
	TEST_ASSERT(count == frames, "%d repeated", count);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("explore_repeat_several");
}

/** 5006 4.5.1.3: with direct range lost and no return route, C explores and keeps the route. */
static void test_explore_route(void)
{
	TEST_START("explore_route");
	before();

	const struct zwave_nwk_rhdr ack = {
		.r_ack = true, .reply = true, .repeaters = 1, .hops = 0, .repeater = {NODE_B}};
	const struct zwave_nwk_ehdr result = {.cmd = ZWAVE_NWK_EXPLORE_RESULT,
					      .result = true,
					      .ttl = 3,
					      .repeaters = 1,
					      .repeater = {NODE_B}};
	uint8_t body[ZWAVE_NWK_RESULT_LEN] = {NODE_C, 0, 0x31, NODE_B};
	const struct logged *l = NULL;
	struct zwave_nwk_ehdr h;

	include_b();
	zwave_radio_remote_block(radio_a, radio_c, true);
	send_start();
	for (int i = 0; i < 40 && l == NULL; i++) {
		k_sleep(K_MSEC(50));
		l = ctl_find_explore(ZWAVE_NWK_EXPLORE_NORMAL, &h, NULL);
	}
	TEST_ASSERT(l != NULL, "no Explore Frame over B");
	TEST_ASSERT(l->f.src == NODE_C, "l->f.src is %lld, not NODE_C", (long long)(l->f.src));
	TEST_ASSERT(l->f.dst == CTL, "l->f.dst is %lld, not CTL", (long long)(l->f.dst));
	TEST_ASSERT(h.repeater[0] == NODE_B, "h.repeater[0] is %lld, not NODE_B",
		    (long long)(h.repeater[0]));
	TEST_ASSERT(memcmp(&l->f.payload[ZWAVE_NWK_EHDR_LEN], route_report, sizeof(route_report)) ==
			    0,
		    "&l->f.payload[ZWAVE_NWK_EHDR_LEN] differs from route_report");

	body[ZWAVE_NWK_RESULT_HANDLE] = l->f.seq;
	ctl_send_explore(NODE_C, 9, &result, body, sizeof(body));
	TEST_ASSERT(k_thread_join(&send_thread, K_SECONDS(4)) == 0,
		    "k_thread_join(&send_thread, K_SECONDS(4)) is not 0");
	TEST_ASSERT(send_result == 0, "send_result is %lld, not 0", (long long)(send_result));

	/* The next frame takes that route at once. */
	send_start();
	k_sleep(K_MSEC(100));
	TEST_ASSERT(ctl_find_routed(NODE_C) != NULL, "route not used");
	ctl_send_routed(NODE_C, &ack, NULL, 0);
	TEST_ASSERT(k_thread_join(&send_thread, K_SECONDS(4)) == 0,
		    "k_thread_join(&send_thread, K_SECONDS(4)) is not 0");
	TEST_ASSERT(send_result == 0, "send_result is %lld, not 0", (long long)(send_result));

	after();
	ZWAVE_TEST_PASS_AND_EXIT("explore_route");
}

static const struct bst_test_instance nwk_explore_tests[] = {
	{.test_id = "explore_header", .test_main_f = test_explore_header},
	{.test_id = "explore_destination", .test_main_f = test_explore_destination},
	{.test_id = "explore_repeat", .test_main_f = test_explore_repeat},
	{.test_id = "explore_repeat_several", .test_main_f = test_explore_repeat_several},
	{.test_id = "explore_route", .test_main_f = test_explore_route},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_nwk_explore_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, nwk_explore_tests);
}
