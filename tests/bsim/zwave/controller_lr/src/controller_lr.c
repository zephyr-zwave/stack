/*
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
#include <zephyr/ztest.h>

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
	peer_start(&node, radio_a, NWI_HOME_ID, ZWAVE_NODE_ID_UNINIT);
	peer_region(&node, region);
	peer_start(&air, radio_c, 0, ZWAVE_NODE_ID_UNINIT);
	peer_region(&air, region);
	zwave_mac_set_promiscuous(&air.mac, true);
	zassert_ok(zwave_ctl_init(&ctl, &nwk, radio_b, &ctl_info, &nwk_cb, &ctl_cb));
	zassert_ok(zwave_mac_set_region(&nwk.mac, ctl_region));
	zassert_ok(zwave_ctl_start(&ctl));
	home = zwave_nwk_home_id(&nwk);
}

static void before(void *fixture)
{
	ARG_UNUSED(fixture);

	start(ZWAVE_RADIO_REGION_US_LR_A, ZWAVE_RADIO_REGION_US_LR);
}

ZTEST_SUITE(zwave_ctl_lr, NULL, NULL, before, NULL, NULL);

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
	zassert_ok(node_send(ZWAVE_NODE_ID_LR_BROADCAST, nif, sizeof(nif)));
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
	zassert_ok(k_sem_take(&event_sem, timeout), "no event");
	zassert_equal(last_event, event, "event %d", last_event);
	zassert_equal(last_event_id, node_id, "NodeID %u", last_event_id);
}

/** Listen for SmartStart, once the controller has told the classic network. */
static void listen(void)
{
	zassert_ok(zwave_ctl_smart_start(&ctl, true));
	k_sleep(SETTLE);
}

/** Give the DSK of the node, once the controller has told the classic network. */
static void add(uint32_t nwi_home_id)
{
	zassert_ok(zwave_ctl_smart_start_add(&ctl, nwi_home_id, DSK_BYTES, true));
	k_sleep(SETTLE);
}

/** Ask to be included, as SmartStart adds the node; it then waits on the Auth HomeID. */
static void request_inclusion(void)
{
	add(NWI_HOME_ID);
	node_info(LR_INCLUDE);
	zassert_ok(zwave_mac_set_address(&node.mac, AUTH_HOME_ID, ZWAVE_NODE_ID_UNINIT));
}

/** Add the node up to S2 bootstrapping (5006 Figure 6.5). */
static void include(void)
{
	node.hook = take_ids;
	request_inclusion();
	expect(ZWAVE_CTL_EVT_NODE_ADDED, FIRST_ID, K_SECONDS(2));
	node.hook = NULL;
	zassert_equal(zwave_ctl_next_lr_node(&ctl, 0), FIRST_ID);
}

/** A controller without a network forms one (5008 clause 3.14). */
ZTEST(zwave_ctl_lr, test_network_formed)
{
	struct zwave_ctl_role role;

	zassert_true(home >= 0xC0000000, "HomeID %08x", home);
	zassert_equal(zwave_nwk_node_id(&nwk), ZWAVE_CTL_NODE_ID);
	zwave_ctl_get_role(&ctl, &role);
	zassert_true(role.primary && role.formed);
	zassert_true(zwave_ctl_has_lr(&ctl));
	zassert_equal(zwave_ctl_next_lr_node(&ctl, 0), 0);
}

/** No Operation, both ways (5008 clause 3.2). */
ZTEST(zwave_ctl_lr, test_nop)
{
	static const uint8_t nop[] = {CC_LR, LR_NOP};
	const struct logged *l;

	include();
	air.log_len = 0;
	zassert_equal(zwave_ctl_remove_failed(&ctl, FIRST_ID), -EADDRINUSE);
	k_sleep(SETTLE);
	l = heard(LR_NOP, 0);
	zassert_not_null(l, "no No Operation of Long Range");
	zassert_equal(l->len, sizeof(nop));
	zassert_equal(l->dst, FIRST_ID);
	zassert_true(l->ack_req);

	node.log_len = 0;
	zassert_ok(node_send(ZWAVE_CTL_NODE_ID, nop, sizeof(nop)), "not acknowledged");
	k_sleep(SETTLE);
	zassert_equal(node.log_len, 0, "answered");
}

/** The controller's Node Information Frame (5008 clause 3.3, 5006 Table 6.4). */
ZTEST(zwave_ctl_lr, test_node_info)
{
	static const uint8_t nif[] = {CC_LR, LR_NIF, 0x80, 0x02, 0x02, GENERIC_STATIC_CONTROLLER,
				      0x00,  0};
	const uint16_t dsts[] = {FIRST_ID, ZWAVE_NODE_ID_LR_BROADCAST};

	include();
	ARRAY_FOR_EACH(dsts, i) {
		const struct logged *l;

		air.log_len = 0;
		zassert_ok(zwave_nwk_send_node_info(&nwk, dsts[i]));
		k_sleep(SETTLE);
		l = heard(LR_NIF, 0);
		zassert_not_null(l, "none to %u", dsts[i]);
		zassert_equal(l->dst, dsts[i]);
		zassert_equal(l->len, sizeof(nif));
		zassert_mem_equal(l->data, nif, sizeof(nif));
	}
}

/** Request Node Information is answered when it is singlecast (5008 clause 3.4). */
ZTEST(zwave_ctl_lr, test_request_node_info)
{
	static const uint8_t request[] = {CC_LR, LR_REQUEST_NIF};

	include();
	air.log_len = 0;
	zassert_ok(node_send(ZWAVE_CTL_NODE_ID, request, sizeof(request)));
	k_sleep(SETTLE);
	zassert_not_null(heard(LR_NIF, 0), "not answered");
	zassert_equal(heard(LR_NIF, 0)->dst, FIRST_ID);

	air.log_len = 0;
	zassert_ok(node_send(ZWAVE_NODE_ID_LR_BROADCAST, request, sizeof(request)));
	k_sleep(SETTLE);
	zassert_is_null(heard(LR_NIF, 0), "answered a broadcast");

	zassert_ok(zwave_mac_set_address(&node.mac, FOREIGN_HOME_ID, FIRST_ID));
	(void)node_send(ZWAVE_CTL_NODE_ID, request, sizeof(request));
	k_sleep(SETTLE);
	zassert_is_null(heard(LR_NIF, 0), "answered another network");
}

/** The exchange of a SmartStart inclusion (5008 clauses 3.8, 3.9, 3.11 and 3.15). */
static void check_smart_start(void)
{
	const struct logged *l;
	uint8_t ids[8] = {CC_LR, LR_ASSIGN_IDS, FIRST_ID >> 8, FIRST_ID & 0xFF};

	listen();
	node_info(LR_PRIME);
	k_sleep(SETTLE);
	zassert_equal(told.count, 1, "Prime told %d times", told.count);
	zassert_equal(told.nwi_home_id, NWI_HOME_ID);
	zassert_true(told.lr && !told.included);

	node.hook = take_ids;
	request_inclusion();
	expect(ZWAVE_CTL_EVT_NODE_ADDED, FIRST_ID, K_SECONDS(2));
	k_sleep(SETTLE);

	l = heard(LR_ASSIGN_IDS, 0);
	zassert_not_null(l, "no Assign IDs");
	sys_put_be32(home, &ids[4]);
	zassert_equal(l->home_id, AUTH_HOME_ID, "on %08x", l->home_id);
	zassert_equal(l->dst, ZWAVE_NODE_ID_UNINIT);
	zassert_true(l->ack_req);
	zassert_equal(l->len, sizeof(ids));
	zassert_mem_equal(l->data, ids, sizeof(ids));

	l = heard(LR_COMPLETE, 0);
	zassert_not_null(l, "no Inclusion Step Complete");
	zassert_equal(l->home_id, home);
	zassert_equal(l->dst, FIRST_ID);
	zassert_equal(l->len, 2);
	zassert_equal(count(LR_NOP), 0, "asked though it acknowledged");
	zassert_equal(zwave_ctl_next_lr_node(&ctl, 0), FIRST_ID);
}

ZTEST(zwave_ctl_lr, test_smart_start)
{
	check_smart_start();
}

/** The same on the European plan. */
ZTEST(zwave_ctl_lr, test_smart_start_eu)
{
	zassert_ok(zwave_mac_stop(&nwk.mac));
	zassert_ok(zwave_mac_stop(&node.mac));
	zassert_ok(zwave_mac_stop(&air.mac));
	zassert_ok(zwave_mac_set_region(&nwk.mac, ZWAVE_RADIO_REGION_EU_LR_A));
	zassert_ok(zwave_mac_start(&nwk.mac));
	zassert_ok(zwave_mac_set_region(&node.mac, ZWAVE_RADIO_REGION_EU_LR));
	zassert_ok(zwave_mac_start(&node.mac));
	zassert_ok(zwave_mac_set_region(&air.mac, ZWAVE_RADIO_REGION_EU_LR));
	zassert_ok(zwave_mac_start(&air.mac));
	check_smart_start();
}

/** A node is included for its own NWI HomeID alone (5008 clause 3.15). */
ZTEST(zwave_ctl_lr, test_smart_start_refused)
{
	listen();
	node_info(LR_INCLUDE);
	k_sleep(SETTLE);
	zassert_is_null(heard(LR_ASSIGN_IDS, 0), "included without its DSK");

	add(NWI_HOME_ID + 2);
	node_info(LR_INCLUDE);
	k_sleep(SETTLE);
	zassert_is_null(heard(LR_ASSIGN_IDS, 0), "included for another DSK");
	zassert_equal(zwave_ctl_next_lr_node(&ctl, 0), 0);
}

/** A node in a network says so, and is not included (5008 clause 3.7). */
ZTEST(zwave_ctl_lr, test_included_info)
{
	uint8_t info[6] = {CC_LR, LR_INCLUDED};

	sys_put_be32(NWI_HOME_ID, &info[2]);
	listen();
	add(NWI_HOME_ID);
	zassert_ok(zwave_mac_set_address(&node.mac, FOREIGN_HOME_ID, FOREIGN_ID));
	air.log_len = 0;
	zassert_ok(node_send(ZWAVE_NODE_ID_LR_BROADCAST, info, sizeof(info)));
	k_sleep(SETTLE);
	zassert_equal(told.count, 1, "not told");
	zassert_equal(told.nwi_home_id, NWI_HOME_ID);
	zassert_true(told.lr && told.included);
	zassert_is_null(heard(LR_ASSIGN_IDS, 0), "included");
}

/** A node that does not take its NodeID is given up (5008 clauses 3.12 and 3.15). */
ZTEST(zwave_ctl_lr, test_assign_no_ack)
{
	int64_t start;

	add(NWI_HOME_ID);
	node_info(LR_INCLUDE);
	start = k_uptime_get();
	zassert_ok(zwave_mac_stop(&node.mac));
	expect(ZWAVE_CTL_EVT_NODE_FAILED, FIRST_ID, K_MSEC(2 * STEP_TIMEOUT_MS));
	zassert_true(k_uptime_get() - start <= STEP_TIMEOUT_MS + 500, "gave up late");
	zassert_true(IN_RANGE(count(LR_NOP), 1, CONFIRM_RETRIES), "%d No Operations",
		     count(LR_NOP));
	zassert_is_null(heard(LR_COMPLETE, 0));
	zassert_equal(zwave_ctl_next_lr_node(&ctl, 0), 0);
}

/** The NodeID was taken but the acknowledgement got lost: No Operation tells (5006 6.5.4.1.4). */
ZTEST(zwave_ctl_lr, test_assign_ack_lost)
{
	add(NWI_HOME_ID);
	node_info(LR_INCLUDE);
	/* It has the NodeID already, so it does not acknowledge the Assign IDs Command. */
	zassert_ok(zwave_mac_set_address(&node.mac, home, FIRST_ID));
	expect(ZWAVE_CTL_EVT_NODE_ADDED, FIRST_ID, K_MSEC(STEP_TIMEOUT_MS));
	k_sleep(SETTLE);
	zassert_not_null(heard(LR_NOP, 0), "no No Operation of Long Range");
	zassert_not_null(heard(LR_COMPLETE, 0));
}

/** A node that is gone is tried directly, then removed as failed (5008 clause 3.13). */
ZTEST(zwave_ctl_lr, test_failing_node)
{
	static const uint8_t get[] = {0x25, 0x02};
	int sent = 0;

	include();
	zassert_ok(zwave_mac_stop(&node.mac));
	air.log_len = 0;
	zassert_true(zwave_nwk_send(&nwk, FIRST_ID, get, sizeof(get)) != 0);
	k_sleep(SETTLE);
	for (size_t i = 0; i < air.log_len; i++) {
		zassert_equal(air.log[i].dst, FIRST_ID);
		zassert_equal(air.log[i].len, sizeof(get), "not direct");
		sent++;
	}
	zassert_true(sent >= MIN_ATTEMPTS, "%d transmissions", sent);
	zassert_ok(zwave_ctl_remove_failed(&ctl, FIRST_ID));
	zassert_equal(zwave_ctl_next_lr_node(&ctl, 0), 0);
}

/** A node asks to leave while the controller removes (5008 clauses 3.6 and 3.16). */
ZTEST(zwave_ctl_lr, test_exclude)
{
	uint8_t ids[8] = {CC_LR, LR_CONFIRM, FIRST_ID >> 8, FIRST_ID & 0xFF};
	const struct logged *l;

	include();
	zassert_ok(zwave_ctl_remove_node(&ctl, ZWAVE_CTL_DIRECT));
	node_info(LR_EXCLUDE);
	expect(ZWAVE_CTL_EVT_NODE_REMOVED, FIRST_ID, K_SECONDS(2));
	k_sleep(SETTLE);
	l = heard(LR_CONFIRM, 0);
	zassert_not_null(l, "no confirmation");
	sys_put_be32(home, &ids[4]);
	zassert_equal(l->dst, FIRST_ID);
	zassert_equal(l->len, sizeof(ids));
	zassert_mem_equal(l->data, ids, sizeof(ids));
	zassert_equal(zwave_ctl_next_lr_node(&ctl, 0), 0);
}

/** A controller that does not remove ignores the request (5008 clause 3.6). */
ZTEST(zwave_ctl_lr, test_exclude_not_asked)
{
	include();
	node_info(LR_EXCLUDE);
	k_sleep(SETTLE);
	zassert_is_null(heard(LR_CONFIRM, 0));
	zassert_equal(zwave_ctl_next_lr_node(&ctl, 0), FIRST_ID);
}

/** A node of another network is removed from it (5008 clauses 3.12 and 3.17). */
ZTEST(zwave_ctl_lr, test_exclude_foreign)
{
	const struct logged *l;
	int64_t asked;

	include();
	zassert_ok(zwave_mac_set_address(&node.mac, FOREIGN_HOME_ID, FOREIGN_ID));
	zassert_ok(zwave_ctl_remove_node(&ctl, ZWAVE_CTL_DIRECT));
	node_info(LR_EXCLUDE);
	asked = k_uptime_get();
	expect(ZWAVE_CTL_EVT_NODE_REMOVED, ZWAVE_NODE_ID_UNINIT, K_SECONDS(3));
	k_sleep(SETTLE);
	l = heard(LR_CONFIRM, 0);
	zassert_not_null(l, "no confirmation");
	zassert_within(l->time - asked, FOREIGN_WAIT_MS + FOREIGN_VARY_MS / 2,
		       FOREIGN_VARY_MS / 2 + 100, "after %lld ms", l->time - asked);
	zassert_equal(l->home_id, home, "not on its own HomeID");
	zassert_equal(l->dst, FOREIGN_ID);
	zassert_false(l->ack_req);
	zassert_equal(sys_get_be32(&l->data[4]), FOREIGN_HOME_ID);
	zassert_equal(zwave_ctl_next_lr_node(&ctl, 0), FIRST_ID);
}
