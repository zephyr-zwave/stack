/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Network layer tests after 5006 and the Network Layer Test Specification (5012).
 *
 * Radio A carries a controller scripted by the test, on a bare MAC with NodeID 1. Radios B and C
 * carry end nodes running the network layer. Links can be cut with zwave_radio_remote_block().
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/ztest.h>
#include <zephyr/zwave/nwk.h>

#include "nwk_internal.h"
#include "zwave_radio_remote.h"

/** HomeID of the controller's network. */
#define HOME_ID         0xC0FFEE01
/** HomeID of another network. */
#define FOREIGN_HOME_ID 0xC0FFEE02
/** NodeID of the controller. */
#define CTL             1
/** NodeID given to end node B. */
#define NODE_B          2
/** NodeID given to end node C. */
#define NODE_C          3
/** A NodeID no node has. */
#define NODE_NONE       9
/** Transfer Presentation Option: NWI and include (5006 Table 4.39). */
#define TP_INCLUDE      0x05
/** Transfer Presentation Option: NWI and exclude. */
#define TP_EXCLUDE      0x03
/** EU channel F2, the R1/R2 channel (5005 Table 3.1). */
#define EU_CH_R1_R2     1
/** How long the network may take to settle after a step. */
#define SETTLE          K_MSEC(300)
/** Most frames the controller records. */
#define MAX_LOG         16
/** HomeID hash of @ref HOME_ID: 0xFF ^ 0xC0 ^ 0xFF ^ 0xEE ^ 0x01 (G.9959 8.1.3.10). */
#define HOME_ID_HASH    0x2F
/** Long continuous beam, in ms (G.9959 8.1.3.12). */
#define BEAM_LONG_MS    1100
/** How long an FL node stays awake after communicating, with slack, in ms (5046 8.4.8). */
#define FL_AWAKE_MS     2200
/** Generic Device Class of the test nodes: Binary Switch. */
#define GENERIC_SWITCH  0x10
/** Specific Device Class: Power Switch. */
#define SPECIFIC_POWER  0x01

static const struct device *const radio_a = DEVICE_DT_GET(DT_NODELABEL(radio_a));
static const struct device *const radio_b = DEVICE_DT_GET(DT_NODELABEL(radio_b));
static const struct device *const radio_c = DEVICE_DT_GET(DT_NODELABEL(radio_c));

/** Command Classes the end nodes advertise. */
static const uint8_t ccs[] = {0x5e, 0x25, 0x86};

/** An FL end node. */
static const struct zwave_nwk_node_info fl_info = {
	.generic = GENERIC_SWITCH,
	.specific = SPECIFIC_POWER,
	.cmd_classes = ccs,
	.cmd_classes_len = sizeof(ccs),
	.fl_interval_ms = ZWAVE_MAC_FL_1000MS,
};

/** What the end nodes advertise. */
static const struct zwave_nwk_node_info info = {
	.generic = GENERIC_SWITCH,
	.specific = SPECIFIC_POWER,
	.cmd_classes = ccs,
	.cmd_classes_len = sizeof(ccs),
};

/** The controller's MAC. */
static struct zwave_mac ctl;
/** End node B. */
static struct zwave_nwk nwk_b;
/** End node C. */
static struct zwave_nwk nwk_c;

/** A frame the controller received, with a copy of its payload. */
struct logged {
	/** The MPDU; @c payload points to @ref data. */
	struct zwave_mac_frame f;
	/** Copy of the payload. */
	uint8_t data[ZWAVE_RADIO_MAX_FRAME_SIZE];
};

/** Frames the controller received. */
static struct logged ctl_log[MAX_LOG];
/** Entries in @ref ctl_log. */
static size_t ctl_log_len;

/** Last network event of each end node, or -1. */
static int last_event_b, last_event_c;
/** Last application frame each end node received. */
static struct logged app_b, app_c;
/** Application frames received by each end node. */
static int app_b_count, app_c_count;

/** Controller MAC callback: record everything. */
static void ctl_rx(struct zwave_mac *mac, const struct zwave_mac_frame *f, void *user_data)
{
	ARG_UNUSED(mac);
	ARG_UNUSED(user_data);

	if (ctl_log_len < MAX_LOG) {
		struct logged *l = &ctl_log[ctl_log_len++];

		l->f = *f;
		memcpy(l->data, f->payload, f->payload_len);
		l->f.payload = l->data;
	}
}

/** End node application frame callback. */
static void app_rx(struct zwave_nwk *nwk, const struct zwave_nwk_rx *rx)
{
	struct logged *l = nwk == &nwk_b ? &app_b : &app_c;

	l->f.src = rx->src;
	l->f.payload_len = rx->len;
	memcpy(l->data, rx->data, rx->len);
	(*(nwk == &nwk_b ? &app_b_count : &app_c_count))++;
}

/** End node event callback. */
static void event(struct zwave_nwk *nwk, enum zwave_nwk_event evt)
{
	*(nwk == &nwk_b ? &last_event_b : &last_event_c) = evt;
}

static const struct zwave_nwk_cb cb = {.rx = app_rx, .event = event};

/**
 * @brief Send from the controller at R2.
 *
 * @param dst Destination NodeID.
 * @param data Payload.
 * @param len Its length.
 * @param ack Whether to ask for a MAC ACK.
 * @return The result of @ref zwave_mac_send.
 */
static int ctl_send(uint8_t dst, const uint8_t *data, uint8_t len, bool ack)
{
	static uint8_t seq;
	const struct zwave_mac_tx tx = {
		.dst = dst,
		.seq = (seq++ % 0xF) + 1,
		.ack_req = ack,
		.channel = EU_CH_R1_R2,
		.rate = ZWAVE_RADIO_RATE_R2,
		.payload = data,
		.payload_len = len,
	};

	return zwave_mac_send(&ctl, &tx);
}

/**
 * @brief Send a routed frame from the controller.
 *
 * @param dst Destination NodeID.
 * @param h Routing header.
 * @param data DLPDU after it.
 * @param len Its length.
 */
static void ctl_send_routed(uint8_t dst, const struct zwave_nwk_rhdr *h, const uint8_t *data,
			    uint8_t len)
{
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	int hlen = zwave_nwk_rhdr_encode(h, buf, sizeof(buf));
	const struct zwave_mac_tx tx = {
		.dst = dst,
		.seq = 1,
		.routed = true,
		.channel = EU_CH_R1_R2,
		.rate = ZWAVE_RADIO_RATE_R2,
		.payload = buf,
		.payload_len = hlen + len,
	};

	memcpy(&buf[hlen], data, len);
	zassert_ok(zwave_mac_send(&ctl, &tx));
}

/**
 * @brief Find the first frame the controller got with a Z-Wave Protocol command.
 *
 * @param cmd The command.
 * @return The frame, or NULL.
 */
static const struct logged *ctl_find(uint8_t cmd)
{
	for (size_t i = 0; i < ctl_log_len; i++) {
		const struct zwave_mac_frame *f = &ctl_log[i].f;

		if (!f->routed && f->payload_len >= 2 && f->payload[0] == ZWAVE_CC_PROTOCOL &&
		    f->payload[1] == cmd) {
			return &ctl_log[i];
		}
	}

	return NULL;
}

/** Count the frames the controller got with a Z-Wave Protocol command. */
static int ctl_count(uint8_t cmd)
{
	int n = 0;

	for (size_t i = 0; i < ctl_log_len; i++) {
		const struct zwave_mac_frame *f = &ctl_log[i].f;

		n += !f->routed && f->payload_len >= 2 && f->payload[0] == ZWAVE_CC_PROTOCOL &&
		     f->payload[1] == cmd;
	}

	return n;
}

/** Fresh controller and end nodes: B new to any network, C included as NodeID 3. */
static void before(void *fixture)
{
	ARG_UNUSED(fixture);

	zwave_radio_stop(radio_a);
	zwave_radio_stop(radio_b);
	zwave_radio_stop(radio_c);
	k_sleep(SETTLE);
	zwave_radio_remote_block(radio_a, radio_c, false);

	zassert_ok(zwave_mac_init(&ctl, radio_a, ctl_rx, NULL));
	zassert_ok(zwave_mac_set_address(&ctl, HOME_ID, CTL));
	zassert_ok(zwave_mac_start(&ctl));
	zassert_ok(zwave_nwk_init(&nwk_b, radio_b, &info, &cb));
	zassert_ok(zwave_nwk_start(&nwk_b, 0, 0));
	zassert_ok(zwave_nwk_init(&nwk_c, radio_c, &info, &cb));
	zassert_ok(zwave_nwk_start(&nwk_c, HOME_ID, NODE_C));

	ctl_log_len = 0;
	last_event_b = -1;
	last_event_c = -1;
	app_b_count = 0;
	app_c_count = 0;
}

/** Include node B as NodeID 2 with the classic procedure of 5006 Figures 4.21 and 4.45. */
static void include_b(void)
{
	const uint8_t tp[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_TRANSFER_PRESENTATION, TP_INCLUDE};
	uint8_t assign[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, NODE_B, 0, 0, 0, 0};
	const uint8_t nop[] = {ZWAVE_CC_NO_OPERATION};
	/* Find Nodes in Range: Speed Present, 2 mask bytes for NodeIDs 1 and 9, AL, R2. */
	const uint8_t find[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_FIND_NODES_IN_RANGE, 0x82, 0x01, 0x01, 0x00, 0x02};
	const uint8_t get[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_GET_NODES_IN_RANGE, 0x00};
	uint32_t random_home = zwave_nwk_home_id(&nwk_b);
	const struct logged *l;

	zassert_true(random_home >= 0xC0000000, "random HomeID %08x", random_home);
	zassert_equal(zwave_nwk_node_id(&nwk_b), 0);

	/* Learn mode: a broadcast NIF from NodeID 0 on the random HomeID. */
	zwave_mac_set_promiscuous(&ctl, true);
	zassert_ok(zwave_nwk_learn_mode(&nwk_b, true));
	k_sleep(SETTLE);
	l = ctl_find(ZWAVE_CMD_NODE_INFO);
	zassert_not_null(l, "no NIF");
	zassert_equal(l->f.dst, ZWAVE_NODE_ID_BROADCAST);
	zassert_equal(l->f.src, 0);
	zassert_equal(l->f.home_id, random_home);
	zassert_false(l->f.ack_req);

	/* The answer to a Transfer Presentation: one NIF to the controller, no ACK asked. */
	ctl_log_len = 0;
	zassert_ok(ctl_send(ZWAVE_NODE_ID_BROADCAST, tp, sizeof(tp), false));
	zassert_ok(ctl_send(ZWAVE_NODE_ID_BROADCAST, tp, sizeof(tp), false));
	k_sleep(SETTLE);
	zassert_equal(ctl_count(ZWAVE_CMD_NODE_INFO), 1);
	l = ctl_find(ZWAVE_CMD_NODE_INFO);
	zassert_equal(l->f.dst, CTL);
	zassert_false(l->f.ack_req);
	zwave_mac_set_promiscuous(&ctl, false);

	/* Assign IDs to NodeID 0 on the joining node's HomeID, acknowledged. */
	sys_put_be32(HOME_ID, &assign[3]);
	zassert_ok(zwave_mac_set_address(&ctl, random_home, CTL));
	zassert_ok(ctl_send(0, assign, sizeof(assign), true), "Assign IDs not acknowledged");
	zassert_ok(zwave_mac_set_address(&ctl, HOME_ID, CTL));
	k_sleep(SETTLE);
	zassert_equal(zwave_nwk_node_id(&nwk_b), NODE_B);
	zassert_equal(zwave_nwk_home_id(&nwk_b), HOME_ID);
	zassert_ok(ctl_send(NODE_B, nop, sizeof(nop), true), "NOP not acknowledged");

	/* Neighbour discovery: NodeID 1 answers the NOP Power, NodeID 9 does not exist. */
	ctl_log_len = 0;
	zassert_ok(ctl_send(NODE_B, find, sizeof(find), true));
	k_sleep(K_MSEC(600));
	zassert_equal(ctl_count(ZWAVE_CMD_NOP_POWER), 1);
	l = ctl_find(ZWAVE_CMD_COMMAND_COMPLETE);
	zassert_not_null(l, "no Command Complete");
	zassert_true(l->f.ack_req);
	zassert_equal(l->f.payload[2], 1, "Command Complete sequence number");
	zassert_equal(last_event_b, -1, "included before Range Info");

	zassert_ok(ctl_send(NODE_B, get, sizeof(get), true));
	k_sleep(SETTLE);
	l = ctl_find(ZWAVE_CMD_NODE_RANGE_INFO);
	zassert_not_null(l, "no Range Info");
	zassert_equal(l->f.payload[2], ZWAVE_NWK_NODE_MASK_SIZE);
	zassert_equal(l->f.payload[3], 0x01, "range mask %02x", l->f.payload[3]);
	zassert_equal(l->f.payload[4], 0x00, "NodeID 9 found");
	zassert_equal(last_event_b, ZWAVE_NWK_EVT_INCLUDED);
}

/** 5006 4.5.4.1 with 4.5.9 neighbour discovery: classic inclusion of an end node. */
ZTEST(zwave_nwk, test_classic_inclusion)
{
	include_b();
}

/** 5006 4.3.2.2: a Request Node Information Frame gets the NIF, acknowledged this time. */
ZTEST(zwave_nwk, test_request_nif)
{
	const uint8_t req[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_REQUEST_NODE_INFO};
	const struct logged *l;

	zassert_ok(ctl_send(NODE_C, req, sizeof(req), true));
	k_sleep(SETTLE);
	l = ctl_find(ZWAVE_CMD_NODE_INFO);
	zassert_not_null(l);
	zassert_equal(l->f.src, NODE_C);
	zassert_true(l->f.ack_req);
	zassert_equal(l->f.payload_len, 2 + 5 + sizeof(ccs));
	zassert_equal(l->f.payload[5], GENERIC_SWITCH);
	zassert_mem_equal(&l->f.payload[7], ccs, sizeof(ccs));
}

/** 5006 4.5.5.1: classic exclusion leaves NodeID 0 and a random HomeID. */
ZTEST(zwave_nwk, test_classic_exclusion)
{
	const uint8_t tp_in[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_TRANSFER_PRESENTATION, TP_INCLUDE};
	const uint8_t tp_out[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_TRANSFER_PRESENTATION, TP_EXCLUDE};
	const uint8_t assign[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, 0, 0, 0, 0, 0};

	zassert_ok(zwave_nwk_learn_mode(&nwk_c, true));
	k_sleep(SETTLE);
	ctl_log_len = 0;
	/* An included node in learn mode answers only an exclusion intent. */
	zassert_ok(ctl_send(ZWAVE_NODE_ID_BROADCAST, tp_in, sizeof(tp_in), false));
	k_sleep(SETTLE);
	zassert_equal(ctl_count(ZWAVE_CMD_NODE_INFO), 0, "answered an inclusion intent");
	zassert_ok(ctl_send(ZWAVE_NODE_ID_BROADCAST, tp_out, sizeof(tp_out), false));
	k_sleep(SETTLE);
	zassert_equal(ctl_count(ZWAVE_CMD_NODE_INFO), 1);

	zassert_ok(ctl_send(NODE_C, assign, sizeof(assign), true));
	k_sleep(SETTLE);
	zassert_equal(last_event_c, ZWAVE_NWK_EVT_EXCLUDED);
	zassert_equal(zwave_nwk_node_id(&nwk_c), 0);
	zassert_true(zwave_nwk_home_id(&nwk_c) >= 0xC0000000);
	zassert_equal(zwave_nwk_send(&nwk_c, CTL, ccs, sizeof(ccs)), -ENOTCONN);
}

/** 5006 Figure 4.30: the controller of another network excludes C, but cannot take it over. */
ZTEST(zwave_nwk, test_foreign_exclusion)
{
	uint8_t assign[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, NODE_B, 0xC0, 0xFF, 0xEE, 0x02};
	const struct zwave_mac_tx tx = {
		.dst = NODE_C,
		.seq = 1,
		.ack_req = true,
		.ack_home_id = HOME_ID,
		.channel = EU_CH_R1_R2,
		.rate = ZWAVE_RADIO_RATE_R2,
		.payload = assign,
		.payload_len = sizeof(assign),
	};

	zassert_ok(zwave_mac_set_address(&ctl, FOREIGN_HOME_ID, CTL));
	zassert_equal(zwave_mac_send(&ctl, &tx), -ETIMEDOUT, "acknowledged out of learn mode");

	zassert_ok(zwave_nwk_learn_mode(&nwk_c, true));
	k_sleep(SETTLE);
	(void)zwave_mac_send(&ctl, &tx);
	k_sleep(SETTLE);
	zassert_equal(zwave_nwk_node_id(&nwk_c), NODE_C, "taken over");
	zassert_equal(zwave_nwk_home_id(&nwk_c), HOME_ID);

	memset(&assign[ASSIGN_ID_NODE], 0, sizeof(assign) - ASSIGN_ID_NODE);
	zassert_ok(zwave_mac_send(&ctl, &tx));
	k_sleep(SETTLE);
	zassert_equal(last_event_c, ZWAVE_NWK_EVT_EXCLUDED);
	zassert_equal(zwave_nwk_node_id(&nwk_c), 0);
}

/** 5006 4.3.2.3.3: Assign IDs outside learn mode, or multicast, is ignored. */
ZTEST(zwave_nwk, test_assign_id_ignored)
{
	const uint8_t assign[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, 7, 0x12, 0x34, 0x56, 0x78};

	zassert_ok(ctl_send(NODE_C, assign, sizeof(assign), true));
	k_sleep(SETTLE);
	zassert_equal(zwave_nwk_node_id(&nwk_c), NODE_C);
	zassert_equal(zwave_nwk_home_id(&nwk_c), HOME_ID);
}

/** Learn mode ends on its own after CONFIG_ZWAVE_NWK_LEARN_TIMEOUT_MS. */
ZTEST(zwave_nwk, test_learn_timeout)
{
	zassert_ok(zwave_nwk_learn_mode(&nwk_b, true));
	k_sleep(K_MSEC(CONFIG_ZWAVE_NWK_LEARN_TIMEOUT_MS + 200));
	zassert_equal(last_event_b, ZWAVE_NWK_EVT_LEARN_TIMEOUT);
}

/** Application frames go up, network frames do not; an end node sends application frames. */
ZTEST(zwave_nwk, test_application_frames)
{
	const uint8_t basic_set[] = {0x20, 0x01, 0xff};
	const uint8_t report[] = {0x20, 0x03, 0xff};

	zassert_ok(ctl_send(NODE_C, basic_set, sizeof(basic_set), true));
	k_sleep(SETTLE);
	zassert_equal(app_c_count, 1);
	zassert_equal(app_c.f.src, CTL);
	zassert_mem_equal(app_c.data, basic_set, sizeof(basic_set));

	zassert_ok(zwave_nwk_send(&nwk_c, CTL, report, sizeof(report)));
	k_sleep(SETTLE);
	zassert_equal(ctl_log_len, 1);
	zassert_mem_equal(ctl_log[0].data, report, sizeof(report));
	zassert_equal(zwave_nwk_send(&nwk_c, NODE_NONE, report, sizeof(report)), -ETIMEDOUT);
}

/**
 * 5006 4.5.1.4 and Figure 4.13: node B repeats a routed frame from the controller to node C,
 * which returns a Routed Acknowledgement along the route.
 */
ZTEST(zwave_nwk, test_repeat)
{
	const struct zwave_nwk_rhdr h = {.repeaters = 1, .repeater = {NODE_B}};
	const uint8_t basic_set[] = {0x20, 0x01, 0x00};
	struct zwave_nwk_rhdr ack;
	const struct logged *l = NULL;

	include_b();
	zwave_radio_remote_block(radio_a, radio_c, true);
	ctl_log_len = 0;
	ctl_send_routed(NODE_C, &h, basic_set, sizeof(basic_set));
	k_sleep(SETTLE);

	zassert_equal(app_c_count, 1, "C did not get the routed frame");
	zassert_mem_equal(app_c.data, basic_set, sizeof(basic_set));
	for (size_t i = 0; i < ctl_log_len; i++) {
		if (ctl_log[i].f.routed && ctl_log[i].f.src == NODE_C) {
			l = &ctl_log[i];
		}
	}
	zassert_not_null(l, "no Routed Acknowledgement back at the controller");
	zassert_equal(l->f.dst, CTL);
	zassert_true(zwave_nwk_rhdr_decode(l->f.payload, l->f.payload_len, &ack) > 0);
	zassert_true(ack.r_ack && ack.reply);
	zassert_equal(ack.hops, ZWAVE_NWK_HOPS_AT_SOURCE);
}

/** Payload node C sends over its return route. */
static const uint8_t route_report[] = {0x25, 0x03, 0x00};

/** Result of zwave_nwk_send() in @ref send_thread. */
static int send_result;

/** Send @ref route_report from node C to the controller. */
static void send_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	send_result = zwave_nwk_send(&nwk_c, CTL, route_report, sizeof(route_report));
}

/** Stack of @ref send_thread. */
static K_THREAD_STACK_DEFINE(send_stack, 2048);
/** Thread that sends while the test plays the controller. */
static struct k_thread send_thread;

/**
 * 5006 4.3.2.12 and 4.5.1.1: an end node out of the controller's range reaches it over its
 * assigned return route once direct transmission fails.
 */
ZTEST(zwave_nwk, test_return_route)
{
	/* Route 0 to the controller over node B, 40 kbit/s destination. */
	const uint8_t arr[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_RETURN_ROUTE, CTL, 0x01, NODE_B, 0, 0, 0, 0x10};
	const struct zwave_nwk_rhdr ack = {
		.r_ack = true, .reply = true, .repeaters = 1, .hops = 0, .repeater = {NODE_B}};
	const struct zwave_nwk_route *route;
	const struct logged *l = NULL;
	struct zwave_nwk_rhdr h;
	int hlen = 0;

	include_b();
	zassert_ok(ctl_send(NODE_C, arr, sizeof(arr), true));
	k_sleep(SETTLE);
	route = zwave_nwk_return_route(&nwk_c, CTL, 0);
	zassert_not_null(route);
	zassert_equal(route->hops, 1);
	zassert_equal(route->repeaters[0], NODE_B);

	zwave_radio_remote_block(radio_a, radio_c, true);
	ctl_log_len = 0;
	send_result = 1;
	k_thread_create(&send_thread, send_stack, K_THREAD_STACK_SIZEOF(send_stack), send_thread_fn,
			NULL, NULL, NULL, K_PRIO_PREEMPT(1), 0, K_NO_WAIT);

	/* Direct attempts fail; wait for the routed frame repeated by B. */
	for (int i = 0; i < 20 && l == NULL; i++) {
		k_sleep(K_MSEC(50));
		for (size_t j = 0; j < ctl_log_len; j++) {
			if (ctl_log[j].f.routed && ctl_log[j].f.src == NODE_C) {
				l = &ctl_log[j];
			}
		}
	}
	zassert_not_null(l, "no routed frame from C");
	hlen = zwave_nwk_rhdr_decode(l->f.payload, l->f.payload_len, &h);
	zassert_true(hlen > 0);
	zassert_equal(h.hops, h.repeaters, "not from the last repeater");
	zassert_mem_equal(&l->f.payload[hlen], route_report, sizeof(route_report));

	ctl_send_routed(NODE_C, &ack, NULL, 0);
	zassert_ok(k_thread_join(&send_thread, K_SECONDS(2)));
	zassert_ok(send_result);
}

/** Whether node B acknowledges a frame. */
static bool b_answers(void)
{
	const uint8_t nop[] = {ZWAVE_CC_NO_OPERATION};

	return ctl_send(NODE_B, nop, sizeof(nop), true) == 0;
}

/**
 * 5006 3.3.5.2 and 5046 8.4.8: an FL node stays awake to be included and in learn mode,
 * otherwise sleeps until a beam, and does not repeat.
 */
ZTEST(zwave_nwk, test_fl_node)
{
	const struct zwave_nwk_rhdr h = {.repeaters = 1, .repeater = {NODE_B}};
	const uint8_t basic_set[] = {0x20, 0x01, 0x00};

	zassert_ok(zwave_mac_stop(&nwk_b.mac));
	zassert_ok(zwave_nwk_init(&nwk_b, radio_b, &fl_info, &cb));
	zassert_ok(zwave_nwk_start(&nwk_b, 0, 0));
	k_msleep(FL_AWAKE_MS);
	include_b();
	zassert_true(b_answers());

	/* Awake, it still does not repeat. */
	zwave_radio_remote_block(radio_a, radio_c, true);
	ctl_send_routed(NODE_C, &h, basic_set, sizeof(basic_set));
	k_sleep(SETTLE);
	zassert_equal(app_c_count, 0, "an FL node repeated");
	zwave_radio_remote_block(radio_a, radio_c, false);

	k_msleep(FL_AWAKE_MS);
	zassert_false(b_answers(), "awake");
	zassert_ok(zwave_radio_tx_beam(
		radio_c,
		&(struct zwave_radio_beam){.node_id = NODE_B, .home_id_hash = HOME_ID_HASH},
		BEAM_LONG_MS));
	zassert_true(b_answers());

	zwave_nwk_keep_awake(&nwk_b, true);
	k_msleep(FL_AWAKE_MS);
	zassert_true(b_answers(), "asleep though kept awake");
	zwave_nwk_keep_awake(&nwk_b, false);
	k_msleep(FL_AWAKE_MS);
	zassert_false(b_answers());

	zassert_ok(zwave_nwk_learn_mode(&nwk_b, true));
	k_msleep(FL_AWAKE_MS);
	zassert_true(b_answers(), "asleep in learn mode");
	zassert_ok(zwave_nwk_learn_mode(&nwk_b, false));
}

/** Stop the end nodes, whose work must not outlive a test. */
static void after(void *fixture)
{
	ARG_UNUSED(fixture);

	(void)zwave_mac_stop(&nwk_b.mac);
	(void)zwave_mac_stop(&nwk_c.mac);
}

ZTEST_SUITE(zwave_nwk, NULL, NULL, before, after, NULL);
