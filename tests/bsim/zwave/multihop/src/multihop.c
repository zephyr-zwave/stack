/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Test of routes and Explore Frames over up to four repeaters, the most there can be (5006
 *	  clause 4.2.2.1.6), among six devices that hear only some of the others.
 *
 * multihop.sh says who hears whom, which changes with time. Device 0 runs the test, the last
 * device answers its requests, those between only repeat.
 */

#include <string.h>
#include <bsim_args_runner.h>
#include <zephyr/device.h>
#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/kernel.h>
#include <zephyr/zwave/nwk.h>
#include "zwave_test.h"

/** Device numbers of the two ends; NodeIDs are one higher. */
#define DEV_SOURCE            0
#define DEV_DESTINATION       5
#define SOURCE                (DEV_SOURCE + 1)
#define DESTINATION           (DEV_DESTINATION + 1)
#define HOME_ID               0xC1234567
/** Start of the stages of multihop.sh, with a margin. */
#define LINE_CUT_MS           60000
#define DETOUR_MS             70000
#define LADDER_MS             80000
#define STAGE_MARGIN_MS       100
/** Explore Frames sent in a stage: the backoffs of the repeaters are random. */
#define EXPLORES              8
/** How many of all of them may collide and get lost. */
#define EXPLORES_LOST_MAX     2
/** Longest wait for an answer; the way back may need to be found. */
#define ANSWER_WAIT           K_SECONDS(5)
/** Longest time for a frame over four repeaters and its acknowledgement: no Explore Frame. */
#define ROUTED_MAX_MS         500
/** The request and the answer: Command Class, Command, then padding or the requests counted. */
#define CC_TEST               0x25
#define CMD_REQUEST           0x02
#define CMD_ANSWER            0x03
#define REQUEST_LEN           2
#define ANSWER_LEN            3
/** A long request: an S2 encapsulated one is not longer. */
#define REQUEST_LONG_LEN      36
/** Generic Device Class: Binary Switch. */
#define GENERIC_SWITCH_BINARY 0x10

static const struct device *const radio = DEVICE_DT_GET(DT_CHOSEN(zephyr_zwave_radio));

static struct zwave_nwk nwk;
/** At the destination, the requests received; at the source, those the last answer counted. */
static uint8_t requests;
/** At the source, the Explore Frames that got no result or no answer. */
static uint8_t explores_lost;
/** Given at every answer. */
static K_SEM_DEFINE(answer_sem, 0, K_SEM_MAX_LIMIT);

static void on_rx(struct zwave_nwk *n, const struct zwave_nwk_rx *rx)
{
	if (rx->len < REQUEST_LEN || rx->data[0] != CC_TEST) {
		return;
	}
	if (rx->data[1] == CMD_REQUEST) {
		const uint8_t answer[ANSWER_LEN] = {CC_TEST, CMD_ANSWER, ++requests};

		(void)zwave_nwk_send(n, rx->src, answer, sizeof(answer));
	} else if (rx->data[1] == CMD_ANSWER && rx->len >= ANSWER_LEN && rx->src == DESTINATION) {
		requests = rx->data[2];
		k_sem_give(&answer_sem);
	}
}

static void node_start(void)
{
	static const struct zwave_nwk_node_info info = {.generic = GENERIC_SWITCH_BINARY};
	static const struct zwave_nwk_cb cb = {.rx = on_rx};

	__ASSERT_NO_MSG(zwave_nwk_init(&nwk, radio, &info, &cb) == 0);
	__ASSERT_NO_MSG(zwave_nwk_start(&nwk, HOME_ID, get_device_nbr() + 1) == 0);
}

/** Wait for a stage of multihop.sh; the previous one must be over. */
static void stage(int64_t start_ms)
{
	TEST_ASSERT(k_uptime_get() < start_ms, "the test takes too long");
	k_sleep(K_TIMEOUT_ABS_MS(start_ms + STAGE_MARGIN_MS));
}

/**
 * @brief Send a request and wait for its answer.
 *
 * @param len Its length.
 * @param took Set to how long the sending took, if not NULL.
 * @return Whether it was delivered and answered.
 */
static bool try_request(uint8_t len, int64_t *took)
{
	const uint8_t req[REQUEST_LONG_LEN] = {CC_TEST, CMD_REQUEST};
	const int64_t start = k_uptime_get();
	int ret;

	k_sem_reset(&answer_sem);
	ret = zwave_nwk_send(&nwk, DESTINATION, req, len);
	if (took != NULL) {
		*took = k_uptime_get() - start;
	}

	return ret == 0 && k_sem_take(&answer_sem, ANSWER_WAIT) == 0;
}

/** Send a request of @p len bytes over a known route: it must arrive once and at once. */
static void request(uint8_t len)
{
	const uint8_t before = requests;
	int64_t took;

	TEST_ASSERT(try_request(len, &took), "not answered");
	TEST_ASSERT(took < ROUTED_MAX_MS, "took %lld ms", took);
	TEST_ASSERT(requests == before + 1, "arrived %u times", requests - before);
}

/** The last route that worked to the destination, or NULL. */
static const struct zwave_nwk_route *last_route(void)
{
	ARRAY_FOR_EACH(nwk.last_route, i) {
		if (nwk.last_route_dst[i] == DESTINATION) {
			return &nwk.last_route[i];
		}
	}

	return NULL;
}

/** Forget the route, find one with an Explore Frame and use it. */
static void explore_and_use(uint8_t len)
{
	const uint8_t before = requests;

	memset(nwk.last_route_dst, ZWAVE_NODE_ID_UNINIT, sizeof(nwk.last_route_dst));
	if (try_request(len, NULL)) {
		TEST_ASSERT(requests == before + 1, "arrived %u times", requests - before);
	} else {
		/* Nobody sends a lost Explore Frame or Search Result again: the user does. */
		explores_lost++;
		TEST_ASSERT(try_request(len, NULL), "lost twice");
	}
	TEST_ASSERT(last_route() != NULL, "no route found");
	request(len);
}

/** Expect the last route to be over these repeaters. */
static void check_route(const uint8_t *repeaters, uint8_t hops)
{
	const struct zwave_nwk_route *r = last_route();

	TEST_ASSERT(r != NULL, "no route");
	TEST_ASSERT(r->hops == hops, "%u repeaters", r->hops);
	TEST_ASSERT(memcmp(r->repeaters, repeaters, hops) == 0,
		    "r->repeaters differs from repeaters");
}

/** Routes, Routed Errors and Explore Frames over several hops (5006 clauses 4.2.3, 4.5.1). */
static void test_four_repeaters(void)
{
	int err;
	TEST_START("source");
	node_start();

	static const uint8_t line[] = {2, 3, 4, 5};
	static const uint8_t detour[] = {2, 3, 5};
	const uint8_t req[] = {CC_TEST, CMD_REQUEST};
	struct zwave_nwk_routes assigned = {.dst = {DESTINATION}};

	/* The line: a return route over four repeaters, then Explore Frames that find the same. */
	assigned.route[0][0] = (struct zwave_nwk_route){
		.hops = sizeof(line),
		.flags = ZWAVE_NWK_ROUTE_DEFINED,
	};
	memcpy(assigned.route[0][0].repeaters, line, sizeof(line));
	zwave_nwk_set_routes(&nwk, &assigned);
	TEST_ASSERT(try_request(REQUEST_LEN, NULL), "not answered");
	request(REQUEST_LONG_LEN);
	check_route(line, sizeof(line));

	zwave_nwk_set_routes(&nwk, &(const struct zwave_nwk_routes){0});
	for (int i = 0; i < EXPLORES; i++) {
		explore_and_use(i % 2 == 0 ? REQUEST_LEN : REQUEST_LONG_LEN);
		check_route(line, sizeof(line));
	}

	/* The third repeater loses the fourth: its Routed Error comes back over two others. */
	stage(LINE_CUT_MS);
	err = zwave_nwk_send(&nwk, DESTINATION, req, sizeof(req));
	TEST_ASSERT(err == -ETIMEDOUT, "zwave_nwk_send returned %d, not -ETIMEDOUT", err);
	TEST_ASSERT(nwk.routed_error, "no Routed Error");

	/* The second one hears the fourth now. */
	stage(DETOUR_MS);
	explore_and_use(REQUEST_LEN);
	check_route(detour, sizeof(detour));

	/* Two repeaters at a time get the same Explore Frame: it must still arrive once. */
	stage(LADDER_MS);
	for (int i = 0; i < EXPLORES; i++) {
		explore_and_use(i % 2 == 0 ? REQUEST_LEN : REQUEST_LONG_LEN);
	}
	TEST_ASSERT(explores_lost <= EXPLORES_LOST_MAX, "%u Explore Frames lost", explores_lost);

	ZWAVE_TEST_PASS_AND_EXIT("source");
}

/** Be a repeater or the destination, until the simulation ends. */
static void node_main(void)
{
	TEST_PASS("node");
	node_start();
	k_sleep(K_FOREVER);
}

static const struct bst_test_instance multihop_tests[] = {
	{.test_id = "source", .test_main_f = test_four_repeaters},
	{.test_id = "node", .test_main_f = node_main},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_multihop_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, multihop_tests);
}

bst_test_install_t test_installers[] = {
	test_multihop_install,
	NULL,
};

int main(void)
{
	bst_main();

	return 0;
}
