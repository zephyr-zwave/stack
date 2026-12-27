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
#include "zwave_test.h"
#include <zephyr/zwave/nwk.h>

#include "nwk_internal.h"
#include "zwave_radio_remote.h"

/** HomeID of the controller's network. */
#define HOME_ID          0xC0FFEE01
/** HomeID of another network. */
#define FOREIGN_HOME_ID  0xC0FFEE02
/** NodeID of the controller. */
#define CTL              1
/** NodeID given to end node B. */
#define NODE_B           2
/** NodeID given to end node C. */
#define NODE_C           3
/** A NodeID no node has. */
#define NODE_NONE        9
/** Transfer Presentation Option: NWI and include (5006 Table 4.39). */
#define TP_INCLUDE       0x05
/** Transfer Presentation Option: NWI and exclude. */
#define TP_EXCLUDE       0x03
/** EU channel F2, the R1/R2 channel (5005 Table 3.1). */
#define EU_CH_R1_R2      1
/** EU channel F1, the R3 channel. */
#define EU_CH_R3         0
/** How long the network may take to settle after a step. */
#define SETTLE           K_MSEC(300)
/** Most frames the controller records. */
#define MAX_LOG          16
/** HomeID hash of @ref HOME_ID: 0xFF ^ 0xC0 ^ 0xFF ^ 0xEE ^ 0x01 (G.9959 8.1.3.10). */
#define HOME_ID_HASH     0x2F
/** Long continuous beam, in ms (G.9959 8.1.3.12). */
#define BEAM_LONG_MS     1100
/** How long an FL node stays awake after communicating, with slack, in ms (5046 8.4.8). */
#define FL_AWAKE_MS      2200
/** Session Tx Random Interval of a new Explore Frame, in ms (5006 Table 4.20). */
#define EXPLORE_INTERVAL 250
/** The longest four repeaters back off for together, with slack (5006 clause 4.2.3.1.6). */
#define EXPLORE_SETTLE   K_MSEC(2700)
/** What learn mode gives direct range before it asks network wide. */
#define LEARN_CLASSIC    K_MSEC(2000)
/** Generic Device Class of the test nodes: Binary Switch. */
#define GENERIC_SWITCH   0x10
/** Specific Device Class: Power Switch. */
#define SPECIFIC_POWER   0x01
/** How long 5011 3.11 keeps all channels busy, in ms. */
#define NOISE_MS         1000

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

/** Channel the controller sends on. */
static uint8_t ctl_channel;
/** Data rate the controller sends at. */
static enum zwave_radio_rate ctl_rate;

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
 * @brief Send from the controller, by default at R2.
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
		.channel = ctl_channel,
		.rate = ctl_rate,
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
		/* A number that only channel configuration 3 allows, there. */
		.seq = h->ch3 ? 0 : 1,
		.routed = true,
		.channel = ctl_channel,
		.rate = ctl_rate,
		.payload = buf,
		.payload_len = hlen + len,
	};

	memcpy(&buf[hlen], data, len);
	TEST_ASSERT_NO_MSG(zwave_mac_send(&ctl, &tx) == 0);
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

/**
 * @brief Send an Explore Frame from the controller.
 *
 * @param dst Destination NodeID.
 * @param seq MAC sequence number.
 * @param h Explore header.
 * @param body What follows it.
 * @param len Its length.
 */
static void ctl_send_explore(uint8_t dst, uint8_t seq, const struct zwave_nwk_ehdr *h,
			     const uint8_t *body, uint8_t len)
{
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	const struct zwave_mac_tx tx = {
		.dst = dst,
		.seq = seq,
		.explore = true,
		.channel = ctl_channel,
		.rate = ctl_rate,
		.payload = buf,
		.payload_len = ZWAVE_NWK_EHDR_LEN + len,
	};

	zwave_nwk_ehdr_encode(h, buf);
	memcpy(&buf[ZWAVE_NWK_EHDR_LEN], body, len);
	TEST_ASSERT_NO_MSG(zwave_mac_send(&ctl, &tx) == 0);
}

/**
 * @brief Find an Explore Frame the controller got.
 *
 * @param cmd Its Command.
 * @param[out] h Its header.
 * @param[out] count How many the controller got; may be NULL.
 * @return The first, or NULL.
 */
static const struct logged *ctl_find_explore(enum zwave_nwk_explore_cmd cmd,
					     struct zwave_nwk_ehdr *h, int *count)
{
	const struct logged *l = NULL;
	struct zwave_nwk_ehdr e;
	int n = 0;

	for (size_t i = 0; i < ctl_log_len; i++) {
		const struct zwave_mac_frame *f = &ctl_log[i].f;

		if (f->header_type != ZWAVE_MAC_HDR_EXPLORE) {
			continue;
		}
		TEST_ASSERT_NO_MSG(zwave_nwk_ehdr_decode(f->payload, f->payload_len, &e) == 0);
		if (e.cmd == cmd && n++ == 0) {
			l = &ctl_log[i];
			*h = e;
		}
	}
	if (count != NULL) {
		*count = n;
	}

	return l;
}

/** Find the last routed frame from @p src the controller got, or NULL. */
static const struct logged *ctl_find_routed(uint8_t src)
{
	const struct logged *l = NULL;

	for (size_t i = 0; i < ctl_log_len; i++) {
		if (ctl_log[i].f.routed && ctl_log[i].f.src == src) {
			l = &ctl_log[i];
		}
	}

	return l;
}

/** Fresh controller and end nodes: B new to any network, C included as NodeID 3. */
static void start_nodes(enum zwave_radio_region region)
{
	zwave_radio_stop(radio_a);
	zwave_radio_stop(radio_b);
	zwave_radio_stop(radio_c);
	k_sleep(SETTLE);
	zwave_radio_remote_block(radio_a, radio_c, false);
	zwave_radio_remote_set_busy(radio_c, 0);
	zwave_radio_remote_set_deaf(radio_a, 0);

	TEST_ASSERT_NO_MSG(zwave_mac_init(&ctl, radio_a, ctl_rx, NULL) == 0);
	TEST_ASSERT_NO_MSG(zwave_mac_set_region(&ctl, region) == 0);
	TEST_ASSERT_NO_MSG(zwave_mac_set_address(&ctl, HOME_ID, CTL) == 0);
	TEST_ASSERT_NO_MSG(zwave_mac_start(&ctl) == 0);
	TEST_ASSERT_NO_MSG(zwave_nwk_init(&nwk_b, radio_b, &info, &cb) == 0);
	TEST_ASSERT_NO_MSG(zwave_mac_set_region(&nwk_b.mac, region) == 0);
	TEST_ASSERT_NO_MSG(zwave_nwk_start(&nwk_b, 0, 0) == 0);
	TEST_ASSERT_NO_MSG(zwave_nwk_init(&nwk_c, radio_c, &info, &cb) == 0);
	TEST_ASSERT_NO_MSG(zwave_mac_set_region(&nwk_c.mac, region) == 0);
	TEST_ASSERT_NO_MSG(zwave_nwk_start(&nwk_c, HOME_ID, NODE_C) == 0);

	ctl_log_len = 0;
	last_event_b = -1;
	last_event_c = -1;
	app_b_count = 0;
	app_c_count = 0;
	ctl_channel = EU_CH_R1_R2;
	ctl_rate = ZWAVE_RADIO_RATE_R2;
}

/** The nodes start in the EU. */
static void before(void)
{
	start_nodes(ZWAVE_RADIO_REGION_EU);
}

/** Stop the end nodes, whose work must not outlive a test. */
static void after(void)
{
	/* before() clears the nodes, which must not be in the kernel's timeout list then. */
	(void)zwave_nwk_learn_mode(&nwk_b, false);
	(void)zwave_nwk_learn_mode(&nwk_c, false);
	k_work_cancel_delayable(&nwk_b.nwi_timeout);
	k_work_cancel_delayable(&nwk_c.nwi_timeout);

	(void)zwave_mac_stop(&nwk_b.mac);
	(void)zwave_mac_stop(&nwk_c.mac);
}

/** Include node B as NodeID 2 with the classic procedure of 5006 Figures 4.21 and 4.45. */
static void include_b(void)
{
	const uint8_t tp[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_TRANSFER_PRESENTATION, TP_INCLUDE};
	uint8_t assign[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, NODE_B, 0, 0, 0, 0};
	const uint8_t nop[] = {ZWAVE_CC_NO_OPERATION};
	/* Find Nodes in Range: Speed Present, 2 mask bytes for NodeIDs 1 and 9, AL, the rate. */
	const uint8_t find[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_FIND_NODES_IN_RANGE, 0x82, 0x01, 0x01, 0x00,
		ctl_rate + 1};
	const uint8_t get[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_GET_NODES_IN_RANGE, 0x00};
	uint32_t random_home = zwave_nwk_home_id(&nwk_b);
	const struct logged *l;

	TEST_ASSERT(random_home >= 0xC0000000, "random HomeID %08x", random_home);
	TEST_ASSERT_NO_MSG(zwave_nwk_node_id(&nwk_b) == 0);

	/* Learn mode: a broadcast NIF from NodeID 0 on the random HomeID. */
	zwave_mac_set_promiscuous(&ctl, true);
	TEST_ASSERT_NO_MSG(zwave_nwk_learn_mode(&nwk_b, true) == 0);
	k_sleep(SETTLE);
	l = ctl_find(ZWAVE_CMD_NODE_INFO);
	TEST_ASSERT(l != NULL, "no NIF");
	TEST_ASSERT_NO_MSG(l->f.dst == ZWAVE_NODE_ID_BROADCAST);
	TEST_ASSERT_NO_MSG(l->f.src == 0);
	TEST_ASSERT_NO_MSG(l->f.home_id == random_home);
	TEST_ASSERT_NO_MSG(!l->f.ack_req);

	/* The answer to each Transfer Presentation: a NIF to the controller, no ACK asked. */
	ctl_log_len = 0;
	for (int i = 0; i < 2; i++) {
		TEST_ASSERT_NO_MSG(ctl_send(ZWAVE_NODE_ID_BROADCAST, tp, sizeof(tp), false) == 0);
		k_sleep(SETTLE);
	}
	TEST_ASSERT(ctl_count(ZWAVE_CMD_NODE_INFO) == 2, "not every one answered");
	l = ctl_find(ZWAVE_CMD_NODE_INFO);
	TEST_ASSERT_NO_MSG(l->f.dst == CTL);
	TEST_ASSERT_NO_MSG(!l->f.ack_req);
	zwave_mac_set_promiscuous(&ctl, false);

	/* Assign IDs to NodeID 0 on the joining node's HomeID, acknowledged. */
	sys_put_be32(HOME_ID, &assign[3]);
	TEST_ASSERT_NO_MSG(zwave_mac_set_address(&ctl, random_home, CTL) == 0);
	TEST_ASSERT(ctl_send(0, assign, sizeof(assign), true) == 0, "Assign IDs not acknowledged");
	TEST_ASSERT_NO_MSG(zwave_mac_set_address(&ctl, HOME_ID, CTL) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(zwave_nwk_node_id(&nwk_b) == NODE_B);
	TEST_ASSERT_NO_MSG(zwave_nwk_home_id(&nwk_b) == HOME_ID);
	TEST_ASSERT(ctl_send(NODE_B, nop, sizeof(nop), true) == 0, "NOP not acknowledged");

	/* Neighbour discovery: NodeID 1 answers the NOP Power, NodeID 9 does not exist. */
	ctl_log_len = 0;
	TEST_ASSERT_NO_MSG(ctl_send(NODE_B, find, sizeof(find), true) == 0);
	k_sleep(K_MSEC(600));
	TEST_ASSERT_NO_MSG(ctl_count(ZWAVE_CMD_NOP_POWER) == 1);
	l = ctl_find(ZWAVE_CMD_COMMAND_COMPLETE);
	TEST_ASSERT(l != NULL, "no Command Complete");
	TEST_ASSERT_NO_MSG(l->f.ack_req);
	TEST_ASSERT(l->f.payload[2] == 1, "Command Complete sequence number");
	TEST_ASSERT(last_event_b == -1, "included before Range Info");

	TEST_ASSERT_NO_MSG(ctl_send(NODE_B, get, sizeof(get), true) == 0);
	k_sleep(SETTLE);
	l = ctl_find(ZWAVE_CMD_NODE_RANGE_INFO);
	TEST_ASSERT(l != NULL, "no Range Info");
	TEST_ASSERT_NO_MSG(l->f.payload[2] == ZWAVE_NWK_NODE_MASK_SIZE);
	TEST_ASSERT(l->f.payload[3] == 0x01, "range mask %02x", l->f.payload[3]);
	TEST_ASSERT(l->f.payload[4] == 0x00, "NodeID 9 found");
	TEST_ASSERT_NO_MSG(last_event_b == ZWAVE_NWK_EVT_INCLUDED);
}

/** 5006 4.5.4.1 with 4.5.9 neighbour discovery: classic inclusion of an end node. */
static void test_classic_inclusion(void)
{
	TEST_START("classic_inclusion");
	before();

	include_b();

	after();
	ZWAVE_TEST_PASS_AND_EXIT("classic_inclusion");
}

/** 5006 4.3.2.2: a Request Node Information Frame gets the NIF, acknowledged this time. */
static void test_request_nif(void)
{
	TEST_START("request_nif");
	before();

	const uint8_t req[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_REQUEST_NODE_INFO};
	const struct logged *l;

	TEST_ASSERT_NO_MSG(ctl_send(NODE_C, req, sizeof(req), true) == 0);
	k_sleep(SETTLE);
	l = ctl_find(ZWAVE_CMD_NODE_INFO);
	TEST_ASSERT_NO_MSG(l != NULL);
	TEST_ASSERT_NO_MSG(l->f.src == NODE_C);
	TEST_ASSERT_NO_MSG(l->f.ack_req);
	TEST_ASSERT_NO_MSG(l->f.payload_len == 2 + 5 + sizeof(ccs));
	TEST_ASSERT_NO_MSG(l->f.payload[5] == GENERIC_SWITCH);
	TEST_ASSERT_NO_MSG(memcmp(&l->f.payload[7], ccs, sizeof(ccs)) == 0);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("request_nif");
}

/** 5006 4.5.5.1: classic exclusion leaves NodeID 0 and a random HomeID. */
static void test_classic_exclusion(void)
{
	TEST_START("classic_exclusion");
	before();

	const uint8_t tp_in[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_TRANSFER_PRESENTATION, TP_INCLUDE};
	const uint8_t tp_out[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_TRANSFER_PRESENTATION, TP_EXCLUDE};
	const uint8_t assign[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, 0, 0, 0, 0, 0};

	TEST_ASSERT_NO_MSG(zwave_nwk_learn_mode(&nwk_c, true) == 0);
	k_sleep(SETTLE);
	ctl_log_len = 0;
	/* An included node in learn mode answers only an exclusion intent. */
	TEST_ASSERT_NO_MSG(ctl_send(ZWAVE_NODE_ID_BROADCAST, tp_in, sizeof(tp_in), false) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT(ctl_count(ZWAVE_CMD_NODE_INFO) == 0, "answered an inclusion intent");
	TEST_ASSERT_NO_MSG(ctl_send(ZWAVE_NODE_ID_BROADCAST, tp_out, sizeof(tp_out), false) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(ctl_count(ZWAVE_CMD_NODE_INFO) == 1);

	TEST_ASSERT_NO_MSG(ctl_send(NODE_C, assign, sizeof(assign), true) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(last_event_c == ZWAVE_NWK_EVT_EXCLUDED);
	TEST_ASSERT_NO_MSG(zwave_nwk_node_id(&nwk_c) == 0);
	TEST_ASSERT_NO_MSG(zwave_nwk_home_id(&nwk_c) >= 0xC0000000);
	TEST_ASSERT_NO_MSG(zwave_nwk_send(&nwk_c, CTL, ccs, sizeof(ccs)) == -ENOTCONN);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("classic_exclusion");
}

/** 5006 Figure 4.30: the controller of another network excludes C, but cannot take it over. */
static void test_foreign_exclusion(void)
{
	TEST_START("foreign_exclusion");
	before();

	uint8_t assign[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, NODE_B, 0xC0, 0xFF, 0xEE, 0x02};
	const struct zwave_mac_tx tx = {
		.dst = NODE_C,
		.seq = 1,
		.ack_req = true,
		.ack_home_id = HOME_ID,
		.channel = ctl_channel,
		.rate = ctl_rate,
		.payload = assign,
		.payload_len = sizeof(assign),
	};

	TEST_ASSERT_NO_MSG(zwave_mac_set_address(&ctl, FOREIGN_HOME_ID, CTL) == 0);
	TEST_ASSERT(zwave_mac_send(&ctl, &tx) == -ETIMEDOUT, "acknowledged out of learn mode");

	TEST_ASSERT_NO_MSG(zwave_nwk_learn_mode(&nwk_c, true) == 0);
	k_sleep(SETTLE);
	(void)zwave_mac_send(&ctl, &tx);
	k_sleep(SETTLE);
	TEST_ASSERT(zwave_nwk_node_id(&nwk_c) == NODE_C, "taken over");
	TEST_ASSERT_NO_MSG(zwave_nwk_home_id(&nwk_c) == HOME_ID);

	memset(&assign[ASSIGN_ID_NODE], 0, sizeof(assign) - ASSIGN_ID_NODE);
	TEST_ASSERT_NO_MSG(zwave_mac_send(&ctl, &tx) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(last_event_c == ZWAVE_NWK_EVT_EXCLUDED);
	TEST_ASSERT_NO_MSG(zwave_nwk_node_id(&nwk_c) == 0);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("foreign_exclusion");
}

/** 5006 4.3.2.3.3: Assign IDs outside learn mode, or multicast, is ignored. */
static void test_assign_id_ignored(void)
{
	TEST_START("assign_id_ignored");
	before();

	const uint8_t assign[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, 7, 0x12, 0x34, 0x56, 0x78};

	TEST_ASSERT_NO_MSG(ctl_send(NODE_C, assign, sizeof(assign), true) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(zwave_nwk_node_id(&nwk_c) == NODE_C);
	TEST_ASSERT_NO_MSG(zwave_nwk_home_id(&nwk_c) == HOME_ID);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("assign_id_ignored");
}

/** 5012 3.20: a HomeID of 0 or a NodeID of 0 alone excludes too; a HomeID given is taken. */
static void test_half_exclusion(void)
{
	TEST_START("half_exclusion");
	before();

	const uint8_t no_node[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, 0, 0xC0, 0xFF, 0xEE, 0x02};
	const uint8_t no_home[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, NODE_B, 0, 0, 0, 0};

	TEST_ASSERT_NO_MSG(zwave_nwk_learn_mode(&nwk_c, true) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(ctl_send(NODE_C, no_node, sizeof(no_node), true) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(last_event_c == ZWAVE_NWK_EVT_EXCLUDED);
	TEST_ASSERT_NO_MSG(zwave_nwk_node_id(&nwk_c) == 0);
	TEST_ASSERT_NO_MSG(zwave_nwk_home_id(&nwk_c) == FOREIGN_HOME_ID);

	TEST_ASSERT_NO_MSG(zwave_nwk_learn_mode(&nwk_b, true) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(zwave_mac_set_address(&ctl, zwave_nwk_home_id(&nwk_b), CTL) == 0);
	TEST_ASSERT_NO_MSG(ctl_send(0, no_home, sizeof(no_home), true) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(last_event_b == ZWAVE_NWK_EVT_EXCLUDED);
	TEST_ASSERT_NO_MSG(zwave_nwk_node_id(&nwk_b) == 0);
	TEST_ASSERT_NO_MSG(zwave_nwk_home_id(&nwk_b) != 0);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("half_exclusion");
}

/** 5012 3.25: Transfer Presentation is not answered once Assign IDs was taken. */
static void test_presentation_included(void)
{
	TEST_START("presentation_included");
	before();

	const uint8_t assign[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, NODE_B, 0xC0, 0xFF, 0xEE, 0x01};
	const uint8_t tp_out[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_TRANSFER_PRESENTATION, TP_EXCLUDE};

	/* No Transfer Presentation before it, as in a network wide inclusion. */
	TEST_ASSERT_NO_MSG(zwave_nwk_learn_mode(&nwk_b, true) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(zwave_mac_set_address(&ctl, zwave_nwk_home_id(&nwk_b), CTL) == 0);
	TEST_ASSERT_NO_MSG(ctl_send(0, assign, sizeof(assign), true) == 0);
	TEST_ASSERT_NO_MSG(zwave_mac_set_address(&ctl, HOME_ID, CTL) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(zwave_nwk_node_id(&nwk_b) == NODE_B);
	ctl_log_len = 0;
	TEST_ASSERT_NO_MSG(ctl_send(ZWAVE_NODE_ID_BROADCAST, tp_out, sizeof(tp_out), false) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT(ctl_count(ZWAVE_CMD_NODE_INFO) == 0, "answered in the middle of an inclusion");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("presentation_included");
}

/** 5012 3.56: a malformed Find Nodes in Range is ignored. */
static void test_find_nodes_invalid(void)
{
	TEST_START("find_nodes_invalid");
	before();

	/* What follows the command: Speed Present and Bitmask Length, bitmask, Wake Up, rate. */
	static const struct {
		uint8_t param[5];
		uint8_t len;
		bool valid;
	} cases[] = {
		{{0x81, 0x01, 0x00, 0x02}, 4, true},
		/* Neither Wake Up Time nor Data rate. */
		{{0x01, 0x01}, 2, true},
		/* Data rate reserved. */
		{{0x81, 0x01, 0x00, 0x04}, 4, false},
		/* A Data rate without Speed Present, as our controller sends it, counts too. */
		{{0x01, 0x01, 0x00, 0x02}, 4, true},
		{{0x01, 0x01, 0x00, 0x04}, 4, false},
		/* No bitmask, then an empty one. */
		{{0x80, 0x00, 0x02}, 3, false},
		{{0x81, 0x00, 0x00, 0x02}, 4, false},
		/* Bitmask Length too long, then too short. */
		{{0x82, 0x01, 0x00, 0x02}, 4, false},
		{{0x81, 0x01, 0x01, 0x00, 0x02}, 5, false},
	};
	uint8_t cmd[DL_PARAM + sizeof(cases[0].param)] = {ZWAVE_CC_PROTOCOL,
							  ZWAVE_CMD_FIND_NODES_IN_RANGE};

	for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
		memcpy(&cmd[DL_PARAM], cases[i].param, cases[i].len);
		ctl_log_len = 0;
		TEST_ASSERT(ctl_send(NODE_C, cmd, DL_PARAM + cases[i].len, true) == 0, "case %zu",
			    i);
		k_sleep(SETTLE);
		TEST_ASSERT(ctl_count(ZWAVE_CMD_COMMAND_COMPLETE) == cases[i].valid, "case %zu", i);
	}

	after();
	ZWAVE_TEST_PASS_AND_EXIT("find_nodes_invalid");
}

/** Learn mode ends on its own after CONFIG_ZWAVE_NWK_LEARN_TIMEOUT_MS. */
static void test_learn_timeout(void)
{
	TEST_START("learn_timeout");
	before();

	TEST_ASSERT_NO_MSG(zwave_nwk_learn_mode(&nwk_b, true) == 0);
	k_sleep(K_MSEC(CONFIG_ZWAVE_NWK_LEARN_TIMEOUT_MS + 200));
	TEST_ASSERT_NO_MSG(last_event_b == ZWAVE_NWK_EVT_LEARN_TIMEOUT);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("learn_timeout");
}

/** 5006 Table 4.73: learn mode lasts its whole time again when started again. */
static void test_learn_restart(void)
{
	TEST_START("learn_restart");
	before();

	TEST_ASSERT_NO_MSG(zwave_nwk_learn_mode(&nwk_b, true) == 0);
	k_sleep(K_MSEC(CONFIG_ZWAVE_NWK_LEARN_TIMEOUT_MS - 1000));
	TEST_ASSERT_NO_MSG(zwave_nwk_learn_mode(&nwk_b, true) == 0);
	k_sleep(K_MSEC(CONFIG_ZWAVE_NWK_LEARN_TIMEOUT_MS - 1000));
	TEST_ASSERT(last_event_b == -1, "ended at the time of the first start");
	k_sleep(K_MSEC(1200));
	TEST_ASSERT_NO_MSG(last_event_b == ZWAVE_NWK_EVT_LEARN_TIMEOUT);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("learn_restart");
}

/** Learn mode on node B and Assign IDs, @p after_ms later, with nothing after it. */
static void assign_b(uint32_t after_ms)
{
	const uint8_t assign[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, NODE_B, 0xC0, 0xFF, 0xEE, 0x01};

	TEST_ASSERT_NO_MSG(zwave_nwk_learn_mode(&nwk_b, true) == 0);
	k_sleep(K_MSEC(after_ms));
	TEST_ASSERT_NO_MSG(zwave_mac_set_address(&ctl, zwave_nwk_home_id(&nwk_b), CTL) == 0);
	TEST_ASSERT_NO_MSG(ctl_send(0, assign, sizeof(assign), true) == 0);
	TEST_ASSERT_NO_MSG(zwave_mac_set_address(&ctl, HOME_ID, CTL) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(zwave_nwk_node_id(&nwk_b) == NODE_B);
	TEST_ASSERT_NO_MSG(last_event_b == -1);
}

/** A node that took Assign IDs is in the network, even if the controller then goes silent. */
static void test_inclusion_interrupted(void)
{
	TEST_START("inclusion_interrupted");
	before();

	/* The controller gets the whole time for the rest of the inclusion. */
	assign_b(CONFIG_ZWAVE_NWK_LEARN_TIMEOUT_MS - 1000);
	k_sleep(K_MSEC(CONFIG_ZWAVE_NWK_LEARN_TIMEOUT_MS - 1000));
	TEST_ASSERT(last_event_b == -1, "event %d at the time of the first start", last_event_b);
	k_sleep(K_MSEC(1200));
	TEST_ASSERT(last_event_b == ZWAVE_NWK_EVT_INCLUDED, "event %d", last_event_b);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("inclusion_interrupted");
}

/** The same when learn mode is ended, or started again, in the middle of an inclusion. */
static void test_inclusion_learn_again(void)
{
	TEST_START("inclusion_learn_again");
	before();

	assign_b(0);
	TEST_ASSERT_NO_MSG(zwave_nwk_learn_mode(&nwk_b, false) == 0);
	TEST_ASSERT(last_event_b == ZWAVE_NWK_EVT_INCLUDED, "ended: event %d", last_event_b);

	start_nodes(ZWAVE_RADIO_REGION_EU);
	assign_b(0);
	TEST_ASSERT_NO_MSG(zwave_nwk_learn_mode(&nwk_b, true) == 0);
	TEST_ASSERT(last_event_b == ZWAVE_NWK_EVT_INCLUDED, "again: event %d", last_event_b);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("inclusion_learn_again");
}

/** Application frames go up, network frames do not; an end node sends application frames. */
static void test_application_frames(void)
{
	TEST_START("application_frames");
	before();

	const uint8_t basic_set[] = {0x20, 0x01, 0xff};
	const uint8_t report[] = {0x20, 0x03, 0xff};

	TEST_ASSERT_NO_MSG(ctl_send(NODE_C, basic_set, sizeof(basic_set), true) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(app_c_count == 1);
	TEST_ASSERT_NO_MSG(app_c.f.src == CTL);
	TEST_ASSERT_NO_MSG(memcmp(app_c.data, basic_set, sizeof(basic_set)) == 0);

	TEST_ASSERT_NO_MSG(zwave_nwk_send(&nwk_c, CTL, report, sizeof(report)) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(ctl_log_len == 1);
	TEST_ASSERT_NO_MSG(memcmp(ctl_log[0].data, report, sizeof(report)) == 0);
	TEST_ASSERT_NO_MSG(zwave_nwk_send(&nwk_c, NODE_NONE, report, sizeof(report)) == -ETIMEDOUT);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("application_frames");
}

/**
 * @brief Check the Incoming Routed RSSI extension of a Routed Acknowledgement that passed one
 *	  repeater (5012 clauses 3.7.4 and 3.8.4).
 *
 * @param h Its routing header.
 */
static void check_routed_rssi(const struct zwave_nwk_rhdr *h)
{
	static const uint8_t unavailable[] = {0x7F, 0x7F, 0x7F};

	TEST_ASSERT_NO_MSG(h->ext_len == 1 + sizeof(unavailable));
	TEST_ASSERT_NO_MSG(h->ext_type == 1);
	TEST_ASSERT((int8_t)h->ext_body[0] < 0, "repeater measured %d dBm", (int8_t)h->ext_body[0]);
	TEST_ASSERT_NO_MSG(memcmp(&h->ext_body[1], unavailable, sizeof(unavailable)) == 0);
}

/**
 * 5006 4.5.1.4 and Figure 4.13: node B repeats a routed frame from the controller to node C,
 * which returns a Routed Acknowledgement along the route.
 */
static void test_repeat(void)
{
	TEST_START("repeat");
	before();

	const struct zwave_nwk_rhdr h = {.repeaters = 1, .repeater = {NODE_B}};
	const uint8_t basic_set[] = {0x20, 0x01, 0x00};
	struct zwave_nwk_rhdr ack;
	const struct logged *l = NULL;

	include_b();
	zwave_radio_remote_block(radio_a, radio_c, true);
	ctl_log_len = 0;
	ctl_send_routed(NODE_C, &h, basic_set, sizeof(basic_set));
	k_sleep(SETTLE);

	TEST_ASSERT(app_c_count == 1, "C did not get the routed frame");
	TEST_ASSERT_NO_MSG(memcmp(app_c.data, basic_set, sizeof(basic_set)) == 0);
	for (size_t i = 0; i < ctl_log_len; i++) {
		if (ctl_log[i].f.routed && ctl_log[i].f.src == NODE_C) {
			l = &ctl_log[i];
		}
	}
	TEST_ASSERT(l != NULL, "no Routed Acknowledgement back at the controller");
	TEST_ASSERT_NO_MSG(l->f.dst == CTL);
	TEST_ASSERT_NO_MSG(zwave_nwk_rhdr_decode(l->f.payload, l->f.payload_len, false, &ack) > 0);
	TEST_ASSERT_NO_MSG(ack.r_ack && ack.reply);
	TEST_ASSERT_NO_MSG(ack.hops == ZWAVE_NWK_HOPS_AT_SOURCE);
	check_routed_rssi(&ack);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("repeat");
}

/** Channels the radio of node C finds busy once @ref free_timer expires, as a bit mask. */
static uint8_t still_busy;

/** The noise on one channel ends. */
static void free_fn(struct k_timer *timer)
{
	ARG_UNUSED(timer);

	zwave_radio_remote_set_busy(radio_c, still_busy);
}

/** Ends the noise on one channel. */
static K_TIMER_DEFINE(free_timer, free_fn, NULL);

/** 5011 3.11: with every channel busy, a broadcast goes out on the first to become free. */
static void test_ch3_cca(void)
{
	TEST_START("ch3_cca");
	before();

	const uint8_t all = BIT_MASK(ZWAVE_RADIO_MAX_CHANNELS);
	const uint8_t nop[] = {0x00, 0x00};

	after();
	start_nodes(ZWAVE_RADIO_REGION_JP);
	for (uint8_t ch = 0; ch < ZWAVE_RADIO_MAX_CHANNELS; ch++) {
		int64_t start = k_uptime_get();

		still_busy = all & ~BIT(ch);
		ctl_log_len = 0;
		zwave_radio_remote_set_busy(radio_c, all);
		k_timer_start(&free_timer, K_MSEC(NOISE_MS), K_NO_WAIT);
		TEST_ASSERT(zwave_nwk_send(&nwk_c, ZWAVE_NODE_ID_BROADCAST, nop, sizeof(nop)) == 0,
			    "channel %u", ch);
		TEST_ASSERT_NO_MSG(k_uptime_get() - start >= NOISE_MS);
		k_sleep(SETTLE);
		TEST_ASSERT_NO_MSG(ctl_log_len == 1);
		TEST_ASSERT_NO_MSG(ctl_log[0].f.channel == ch);
	}

	after();
	ZWAVE_TEST_PASS_AND_EXIT("ch3_cca");
}

/** Channel configuration 3: classic inclusion, a routed frame and its acknowledgement. */
static void test_ch3(void)
{
	TEST_START("ch3");
	before();

	struct zwave_nwk_rhdr h = {.ch3 = true, .repeaters = 1, .repeater = {NODE_B}};
	const uint8_t basic_set[] = {0x20, 0x01, 0x00};
	struct zwave_nwk_rhdr reply;
	const struct logged *l;

	after();
	start_nodes(ZWAVE_RADIO_REGION_JP);
	ctl_channel = 0;
	ctl_rate = ZWAVE_RADIO_RATE_R3;
	include_b();

	zwave_radio_remote_block(radio_a, radio_c, true);
	ctl_log_len = 0;
	ctl_send_routed(NODE_C, &h, basic_set, sizeof(basic_set));
	k_sleep(SETTLE);
	TEST_ASSERT(app_c_count == 1, "C did not get the routed frame");
	TEST_ASSERT_NO_MSG(memcmp(app_c.data, basic_set, sizeof(basic_set)) == 0);
	l = ctl_find_routed(NODE_C);
	TEST_ASSERT(l != NULL, "no Routed Acknowledgement back at the controller");
	TEST_ASSERT_NO_MSG(l->f.seq == 0);
	TEST_ASSERT_NO_MSG(zwave_nwk_rhdr_decode(l->f.payload, l->f.payload_len, true, &reply) > 0);
	TEST_ASSERT_NO_MSG(reply.r_ack && reply.reply);
	check_routed_rssi(&reply);

	/* The repeater sends the whole beam to a node that does not answer it, then the frame. */
	h.dst_wake_up = ZWAVE_NWK_DST_WAKE_UP_FRAGMENTED;
	ctl_send_routed(NODE_C, &h, basic_set, sizeof(basic_set));
	k_sleep(SETTLE);
	TEST_ASSERT(app_c_count == 1, "no beam before the frame");
	k_msleep(ZWAVE_MAC_FRAGMENTED_BEAM_MS);
	TEST_ASSERT_NO_MSG(app_c_count == 2);

	/* And a Routed Error if that one does not take it either. */
	ctl_log_len = 0;
	ctl_send_routed(NODE_NONE, &h, basic_set, sizeof(basic_set));
	k_msleep(ZWAVE_MAC_FRAGMENTED_BEAM_MS + MSEC_PER_SEC);
	l = ctl_find_routed(NODE_NONE);
	TEST_ASSERT(l != NULL, "no Routed Error");
	TEST_ASSERT_NO_MSG(zwave_nwk_rhdr_decode(l->f.payload, l->f.payload_len, true, &reply) > 0);
	TEST_ASSERT_NO_MSG(reply.r_err);
	TEST_ASSERT_NO_MSG(reply.ext_len == 0);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("ch3");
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

/** Start @ref send_thread. */
static void send_start(void)
{
	ctl_log_len = 0;
	send_result = 1;
	k_thread_create(&send_thread, send_stack, K_THREAD_STACK_SIZEOF(send_stack), send_thread_fn,
			NULL, NULL, NULL, K_PRIO_PREEMPT(1), 0, K_NO_WAIT);
}

/** Send @p n NOPs from C and check that their sequence numbers go up, and from @p max to @p min. */
static void check_seq(int n, uint8_t min, uint8_t max)
{
	int last = -1;

	for (int i = 0; i < n; i++) {
		uint8_t seq;

		ctl_log_len = 0;
		TEST_ASSERT_NO_MSG(zwave_nwk_send_test(&nwk_c, CTL, 0, false) == 0);
		TEST_ASSERT_NO_MSG(ctl_log_len == 1);
		seq = ctl_log[0].f.seq;
		TEST_ASSERT(last < 0 || seq == (last == max ? min : last + 1), "%u after %d", seq,
			    last);
		last = seq;
	}
}

/** G.9959 8.1.3.3.7: 1 to 15 in channel configurations 1 and 2; 8.1.3.5: 0 to 255 in 3. */
static void test_sequence_number(void)
{
	TEST_START("sequence_number");
	before();

	check_seq(17, 1, 0xF);

	after();
	start_nodes(ZWAVE_RADIO_REGION_JP);
	check_seq(257, 0, 0xFF);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("sequence_number");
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
	TEST_ASSERT_NO_MSG(ctl_send(NODE_C, arr, sizeof(arr), true) == 0);
	k_sleep(SETTLE);
	route = zwave_nwk_return_route(&nwk_c, CTL, 0);
	TEST_ASSERT_NO_MSG(route != NULL);
	TEST_ASSERT_NO_MSG(route->hops == 1);
	TEST_ASSERT_NO_MSG(route->repeaters[0] == NODE_B);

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
	TEST_ASSERT_NO_MSG(hlen > 0);
	TEST_ASSERT(h.hops == h.repeaters, "not from the last repeater");
	TEST_ASSERT_NO_MSG(memcmp(&l->f.payload[hlen], route_report, sizeof(route_report)) == 0);

	/* Listen in on C, which acknowledges the Routed Acknowledgement to the repeater, once. */
	zwave_radio_remote_block(radio_a, radio_c, false);
	zwave_mac_set_promiscuous(&ctl, true);
	ctl_log_len = 0;
	ctl_send_routed(NODE_C, &ack, NULL, 0);
	TEST_ASSERT_NO_MSG(k_thread_join(&send_thread, K_SECONDS(2)) == 0);
	k_sleep(SETTLE);
	zwave_mac_set_promiscuous(&ctl, false);
	TEST_ASSERT_NO_MSG(send_result == 0);
	for (size_t j = 0; j < ctl_log_len; j++) {
		if (ctl_log[j].f.header_type == ZWAVE_MAC_HDR_ACK) {
			TEST_ASSERT_NO_MSG(ctl_log[j].f.src == NODE_C);
			TEST_ASSERT_NO_MSG(ctl_log[j].f.dst == NODE_B);
			acks++;
		}
	}
	TEST_ASSERT_NO_MSG(acks == 1);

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

	TEST_ASSERT_NO_MSG(ctl_send(NODE_C, brief, sizeof(brief), true) == 0);
	TEST_ASSERT_NO_MSG(ctl_send(NODE_C, cut, sizeof(cut), true) == 0);
	k_sleep(SETTLE);
	route = zwave_nwk_return_route(&nwk_c, CTL, 0);
	TEST_ASSERT_NO_MSG(route != NULL);
	TEST_ASSERT_NO_MSG(route->hops == 1);
	TEST_ASSERT_NO_MSG(route->repeaters[0] == NODE_B);
	TEST_ASSERT(zwave_nwk_return_route(&nwk_c, CTL, 1) == NULL, "a repeater is missing");

	TEST_ASSERT_NO_MSG(ctl_send(NODE_C, suc, sizeof(suc), true) == 0);
	suc[3] = 0x11;
	TEST_ASSERT_NO_MSG(ctl_send(NODE_C, suc, sizeof(suc), true) == 0);
	suc[2] = 0;
	suc[3] = 0x10;
	TEST_ASSERT_NO_MSG(ctl_send(NODE_C, suc, sizeof(suc), true) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(zwave_nwk_return_route(&nwk_c, CTL, 0) != NULL);
	TEST_ASSERT(zwave_nwk_return_route(&nwk_c, CTL, 1) == NULL, "not erased");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("return_route_forms");
}

/** 5011 3.8: a multicast reaches the application of the nodes in its mask, and no other. */
static void test_multicast(void)
{
	TEST_START("multicast");
	before();

	static const uint8_t on[] = {0x25, 0x01, 0xFF};
	uint8_t mask[ZWAVE_MAC_MCAST_MASK_SIZE] = {BIT(NODE_C - 1)};
	struct zwave_mac_tx tx = {
		.seq = 1,
		.channel = EU_CH_R3,
		.rate = ZWAVE_RADIO_RATE_R3,
		.mcast_mask = mask,
		.payload = on,
		.payload_len = sizeof(on),
	};

	TEST_ASSERT_NO_MSG(zwave_mac_send(&ctl, &tx) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(app_c_count == 1);
	TEST_ASSERT_NO_MSG(memcmp(app_c.data, on, sizeof(on)) == 0);

	mask[0] = BIT(NODE_B - 1);
	tx.seq++;
	TEST_ASSERT_NO_MSG(zwave_mac_send(&ctl, &tx) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT(app_c_count == 1, "a multicast for others arrived");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("multicast");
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
	TEST_ASSERT_NO_MSG(ctl_send(NODE_C, direct, sizeof(direct), true) == 0);
	TEST_ASSERT_NO_MSG(ctl_send(NODE_C, over_b, sizeof(over_b), true) == 0);
	TEST_ASSERT_NO_MSG(ctl_send(NODE_C, priority, sizeof(priority), true) == 0);
	k_sleep(SETTLE);

	/* Route 2 was never assigned. */
	send_start();
	TEST_ASSERT_NO_MSG(k_thread_join(&send_thread, K_SECONDS(2)) == 0);
	TEST_ASSERT_NO_MSG(send_result == 0);
	l = first_from_c();
	TEST_ASSERT_NO_MSG(l != NULL);
	TEST_ASSERT(!l->f.routed, "an undefined route became the priority route");

	priority[3] = 1;
	TEST_ASSERT_NO_MSG(ctl_send(NODE_C, priority, sizeof(priority), true) == 0);
	k_sleep(SETTLE);
	send_start();
	l = NULL;
	for (int i = 0; i < 20 && l == NULL; i++) {
		k_sleep(K_MSEC(10));
		l = first_from_c();
	}
	TEST_ASSERT_NO_MSG(l != NULL);
	TEST_ASSERT(l->f.routed, "the priority route was not tried first");
	k_sleep(K_MSEC(50));
	ctl_send_routed(NODE_C, &ack, NULL, 0);
	TEST_ASSERT_NO_MSG(k_thread_join(&send_thread, K_SECONDS(2)) == 0);
	TEST_ASSERT_NO_MSG(send_result == 0);

	/* The priority moves to route 0. */
	priority[3] = 0;
	TEST_ASSERT_NO_MSG(ctl_send(NODE_C, priority, sizeof(priority), true) == 0);
	k_sleep(SETTLE);
	send_start();
	TEST_ASSERT_NO_MSG(k_thread_join(&send_thread, K_SECONDS(2)) == 0);
	l = first_from_c();
	TEST_ASSERT_NO_MSG(l != NULL);
	TEST_ASSERT(!l->f.routed, "the old priority route is still first");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("priority_route");
}

/** 5006 4.3.2.22.3: a Lost Command goes on to the SUC once that is known, else nowhere. */
static void test_lost(void)
{
	TEST_START("lost");
	before();

	const uint8_t arr[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_SUC_RETURN_ROUTE, CTL, 0x00, 0, 0, 0, 0, 0x10};
	const uint8_t lost[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_LOST, NODE_B};
	const struct logged *l;

	include_b();
	ctl_log_len = 0;
	TEST_ASSERT_NO_MSG(zwave_nwk_send(&nwk_b, NODE_C, lost, sizeof(lost)) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT(first_from_c() == NULL, "forwarded without a SUC");

	TEST_ASSERT_NO_MSG(ctl_send(NODE_C, arr, sizeof(arr), true) == 0);
	k_sleep(SETTLE);
	ctl_log_len = 0;
	TEST_ASSERT_NO_MSG(zwave_nwk_send(&nwk_b, NODE_C, lost, sizeof(lost)) == 0);
	k_sleep(SETTLE);
	l = first_from_c();
	TEST_ASSERT(l != NULL, "not forwarded to the SUC");
	TEST_ASSERT_NO_MSG(l->f.dst == CTL);
	TEST_ASSERT_NO_MSG(memcmp(l->f.payload, lost, sizeof(lost)) == 0);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("lost");
}

/** The return route command @p cmd: Route Number 0 to @p dst in direct range, for node C. */
static void assign_direct(uint8_t cmd, uint8_t dst)
{
	const uint8_t arr[] = {ZWAVE_CC_PROTOCOL, cmd, dst, 0x00, 0, 0, 0, 0, 0x10};

	TEST_ASSERT_NO_MSG(ctl_send(NODE_C, arr, sizeof(arr), true) == 0);
	k_sleep(SETTLE);
}

/** Have node B send a Lost Command to node C, and check that it goes on to the controller. */
static void check_lost_to_ctl(void)
{
	const uint8_t lost[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_LOST, NODE_B};
	const struct logged *l;

	ctl_log_len = 0;
	TEST_ASSERT_NO_MSG(zwave_nwk_send(&nwk_b, NODE_C, lost, sizeof(lost)) == 0);
	k_sleep(SETTLE);
	l = first_from_c();
	TEST_ASSERT(l != NULL, "the SUC is forgotten");
	TEST_ASSERT_NO_MSG(l->f.dst == CTL);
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

/** A new Normal Explore Frame's header. */
static const struct zwave_nwk_ehdr normal = {
	.cmd = ZWAVE_NWK_EXPLORE_NORMAL,
	.interval_ms = EXPLORE_INTERVAL,
	.ttl = ZWAVE_NWK_EXPLORE_TTL,
};

/** 5006 Tables 4.14 to 4.21: Explore Frame headers, and those that make no sense. */
static void test_explore_header(void)
{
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
	TEST_ASSERT_NO_MSG(memcmp(buf, raw, sizeof(raw)) == 0);
	TEST_ASSERT_NO_MSG(zwave_nwk_ehdr_decode(raw, sizeof(raw), &d) == 0);
	TEST_ASSERT_NO_MSG(d.ttl == 3);
	TEST_ASSERT_NO_MSG(d.repeaters == 1);
	TEST_ASSERT_NO_MSG(d.repeater[0] == NODE_C);
	TEST_ASSERT(zwave_nwk_ehdr_decode(raw, sizeof(raw) - 1, &d) == -EBADMSG, "short");

	TEST_ASSERT_NO_MSG(zwave_nwk_ehdr_decode(result, sizeof(result), &d) == 0);
	TEST_ASSERT_NO_MSG(d.result);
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

	TEST_ASSERT_NO_MSG(app_c_count == 1);
	TEST_ASSERT_NO_MSG(memcmp(app_c.data, basic_set, sizeof(basic_set)) == 0);
	l = ctl_find_explore(ZWAVE_NWK_EXPLORE_RESULT, &h, &count);
	TEST_ASSERT(l != NULL, "no Search Result");
	TEST_ASSERT_NO_MSG(count == 1);
	TEST_ASSERT_NO_MSG(l->f.src == NODE_C);
	TEST_ASSERT_NO_MSG(l->f.dst == CTL);
	TEST_ASSERT_NO_MSG(!l->f.ack_req);
	TEST_ASSERT_NO_MSG(h.ttl == 3);
	TEST_ASSERT_NO_MSG(h.repeaters == 1);
	TEST_ASSERT_NO_MSG(h.repeater[0] == NODE_NONE);
	TEST_ASSERT_NO_MSG(h.interval_ms == 0);
	TEST_ASSERT_NO_MSG(memcmp(&l->f.payload[ZWAVE_NWK_EHDR_LEN], want, sizeof(want)) == 0);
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
	TEST_ASSERT_NO_MSG(app_c_count == 0);
	l = ctl_find_explore(ZWAVE_NWK_EXPLORE_NORMAL, &h, &count);
	TEST_ASSERT(l != NULL, "not repeated");
	TEST_ASSERT_NO_MSG(count == 1);
	TEST_ASSERT_NO_MSG(l->f.src == CTL);
	TEST_ASSERT_NO_MSG(l->f.dst == NODE_NONE);
	TEST_ASSERT_NO_MSG(l->f.seq == 1);
	TEST_ASSERT_NO_MSG(h.ttl == 3);
	TEST_ASSERT_NO_MSG(h.repeaters == 1);
	TEST_ASSERT_NO_MSG(h.repeater[0] == NODE_C);
	TEST_ASSERT_NO_MSG(
		memcmp(&l->f.payload[ZWAVE_NWK_EHDR_LEN], basic_set, sizeof(basic_set)) == 0);

	/* Broadcast: repeated and delivered, without a Search Result. */
	ctl_log_len = 0;
	ctl_send_explore(ZWAVE_NODE_ID_BROADCAST, 2, &normal, basic_set, sizeof(basic_set));
	k_sleep(EXPLORE_SETTLE);
	TEST_ASSERT_NO_MSG(app_c_count == 1);
	TEST_ASSERT_NO_MSG(ctl_find_explore(ZWAVE_NWK_EXPLORE_NORMAL, &h, NULL) != NULL);
	TEST_ASSERT_NO_MSG(ctl_find_explore(ZWAVE_NWK_EXPLORE_RESULT, &h, NULL) == NULL);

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
	TEST_ASSERT_NO_MSG(h.ttl == ZWAVE_NWK_EXPLORE_TTL);
	TEST_ASSERT_NO_MSG(h.repeaters == 0);
	TEST_ASSERT_NO_MSG(h.repeater[0] == NODE_C);
	TEST_ASSERT_NO_MSG(memcmp(&l->f.payload[ZWAVE_NWK_EHDR_LEN], result, sizeof(result)) == 0);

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

/** Send from C to the controller, which acknowledges by itself; returns the time it took. */
static int64_t send_direct_c(void)
{
	const int64_t start = k_uptime_get();

	ctl_log_len = 0;
	TEST_ASSERT_NO_MSG(zwave_nwk_send(&nwk_c, CTL, route_report, sizeof(route_report)) == 0);
	TEST_ASSERT_NO_MSG(ctl_log_len == 1);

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
	TEST_ASSERT_NO_MSG(ctl_send(NODE_C, nop, sizeof(nop), true) == 0);
	k_sleep(SETTLE);
	(void)send_direct_c();
	TEST_ASSERT_NO_MSG(ctl_log[0].f.rate == ZWAVE_RADIO_RATE_R3);
	TEST_ASSERT_NO_MSG(!ctl_log[0].f.speed_modified);

	zwave_radio_remote_set_deaf(radio_a, BIT(ZWAVE_RADIO_RATE_R3));
	first = send_direct_c();
	TEST_ASSERT_NO_MSG(ctl_log[0].f.rate == ZWAVE_RADIO_RATE_R2);
	TEST_ASSERT_NO_MSG(ctl_log[0].f.speed_modified);

	/* Remembered: at once at that rate. */
	TEST_ASSERT(send_direct_c() < first / 2, "100 kbit/s tried again");
	TEST_ASSERT_NO_MSG(ctl_log[0].f.rate == ZWAVE_RADIO_RATE_R2);
	TEST_ASSERT_NO_MSG(ctl_log[0].f.speed_modified);

	/* Until the node is heard at 100 kbit/s again. */
	zwave_radio_remote_set_deaf(radio_a, 0);
	TEST_ASSERT_NO_MSG(ctl_send(NODE_C, nop, sizeof(nop), true) == 0);
	k_sleep(SETTLE);
	(void)send_direct_c();
	TEST_ASSERT_NO_MSG(ctl_log[0].f.rate == ZWAVE_RADIO_RATE_R3);
	TEST_ASSERT_NO_MSG(!ctl_log[0].f.speed_modified);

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
	TEST_ASSERT_NO_MSG(l->f.rate == ZWAVE_RADIO_RATE_R2);
	ctl_send_routed(NODE_C, &ack, NULL, 0);
	TEST_ASSERT_NO_MSG(k_thread_join(&send_thread, K_SECONDS(4)) == 0);
	TEST_ASSERT_NO_MSG(send_result == 0);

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
	TEST_ASSERT_NO_MSG(ctl_send(NODE_C, arr, sizeof(arr), true) == 0);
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
	TEST_ASSERT_NO_MSG(l->f.src == NODE_C);
	TEST_ASSERT_NO_MSG(l->f.dst == CTL);
	TEST_ASSERT_NO_MSG(h.repeater[0] == NODE_B);
	TEST_ASSERT_NO_MSG(
		memcmp(&l->f.payload[ZWAVE_NWK_EHDR_LEN], route_report, sizeof(route_report)) == 0);

	body[ZWAVE_NWK_RESULT_HANDLE] = l->f.seq;
	ctl_send_explore(NODE_C, 9, &result, body, sizeof(body));
	TEST_ASSERT_NO_MSG(k_thread_join(&send_thread, K_SECONDS(4)) == 0);
	TEST_ASSERT_NO_MSG(send_result == 0);

	/* The next frame takes that route at once. */
	send_start();
	k_sleep(K_MSEC(100));
	TEST_ASSERT(ctl_find_routed(NODE_C) != NULL, "route not used");
	ctl_send_routed(NODE_C, &ack, NULL, 0);
	TEST_ASSERT_NO_MSG(k_thread_join(&send_thread, K_SECONDS(4)) == 0);
	TEST_ASSERT_NO_MSG(send_result == 0);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("explore_route");
}

/** With the channel of the last rate busy, C still reaches the controller, on the other one. */
static void test_busy_channel(void)
{
	TEST_START("busy_channel");
	before();

	const uint8_t nop[] = {ZWAVE_CC_NO_OPERATION};
	const struct zwave_mac_tx tx = {
		.dst = NODE_C,
		.seq = 1,
		.ack_req = true,
		.channel = EU_CH_R3,
		.rate = ZWAVE_RADIO_RATE_R3,
		.payload = nop,
		.payload_len = sizeof(nop),
	};
	const struct zwave_nwk_ehdr result = {
		.cmd = ZWAVE_NWK_EXPLORE_RESULT, .result = true, .ttl = ZWAVE_NWK_EXPLORE_TTL};
	uint8_t body[ZWAVE_NWK_RESULT_LEN] = {NODE_C, 0, 0x40};
	const struct logged *l = NULL;
	struct zwave_nwk_ehdr h;

	/* C hears the controller at R3, so answers at R3. */
	TEST_ASSERT_NO_MSG(zwave_mac_send(&ctl, &tx) == 0);
	k_sleep(SETTLE);
	zwave_radio_remote_set_busy(radio_c, BIT(EU_CH_R3));
	send_start();
	for (int i = 0; i < 40 && l == NULL; i++) {
		k_sleep(K_MSEC(50));
		l = ctl_find_explore(ZWAVE_NWK_EXPLORE_NORMAL, &h, NULL);
	}
	TEST_ASSERT(l != NULL, "nothing sent on the free channel");
	TEST_ASSERT_NO_MSG(
		memcmp(&l->f.payload[ZWAVE_NWK_EHDR_LEN], route_report, sizeof(route_report)) == 0);

	body[ZWAVE_NWK_RESULT_HANDLE] = l->f.seq;
	ctl_send_explore(NODE_C, 9, &result, body, sizeof(body));
	TEST_ASSERT_NO_MSG(k_thread_join(&send_thread, K_SECONDS(4)) == 0);
	TEST_ASSERT_NO_MSG(send_result == 0);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("busy_channel");
}

/** Set NWI mode in the whole network (5006 clause 4.3.2.29). */
static void set_nwi(uint8_t seq, uint8_t mode, uint8_t minutes)
{
	const uint8_t cmd[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_SET_NWI_MODE, mode, minutes};

	ctl_send_explore(ZWAVE_NODE_ID_BROADCAST, seq, &normal, cmd, sizeof(cmd));
	k_sleep(EXPLORE_SETTLE);
}

/** 5006 4.3.2.29: NWI mode ends on command, after its Timeout, or after 5 min. */
static void test_nwi_mode(void)
{
	TEST_START("nwi_mode");
	before();

	uint8_t body[ZWAVE_NWK_EHDR_HOME_LEN + 1] = {0};
	struct zwave_nwk_ehdr sent = normal, h;
	uint8_t seq = 1;

	sent.cmd = ZWAVE_NWK_EXPLORE_INCLUSION;
	zwave_mac_set_promiscuous(&ctl, true);
	ctl_send_explore(ZWAVE_NODE_ID_BROADCAST, seq++, &sent, body, sizeof(body));
	k_sleep(EXPLORE_SETTLE);
	TEST_ASSERT(ctl_find_explore(ZWAVE_NWK_EXPLORE_INCLUSION, &h, NULL) == NULL,
		    "NWI mode off");

	set_nwi(seq++, NWI_MODE_ON, 1);
	k_sleep(K_SECONDS(50));
	ctl_log_len = 0;
	ctl_send_explore(ZWAVE_NODE_ID_BROADCAST, seq++, &sent, body, sizeof(body));
	k_sleep(EXPLORE_SETTLE);
	TEST_ASSERT(ctl_find_explore(ZWAVE_NWK_EXPLORE_INCLUSION, &h, NULL) != NULL,
		    "NWI mode ended early");
	k_sleep(K_SECONDS(12));
	ctl_log_len = 0;
	ctl_send_explore(ZWAVE_NODE_ID_BROADCAST, seq++, &sent, body, sizeof(body));
	k_sleep(EXPLORE_SETTLE);
	TEST_ASSERT(ctl_find_explore(ZWAVE_NWK_EXPLORE_INCLUSION, &h, NULL) == NULL,
		    "NWI mode goes on");

	/* Timeout 0 is the default of 5 minutes: read it, as waiting takes long to simulate. */
	set_nwi(seq++, NWI_MODE_ON, 0);
	TEST_ASSERT_NO_MSG(
		IN_RANGE(k_ticks_to_ms_near64(k_work_delayable_remaining_get(&nwk_c.nwi_timeout)),
			 5 * 60 * MSEC_PER_SEC - 4 * MSEC_PER_SEC,
			 5 * 60 * MSEC_PER_SEC + 4 * MSEC_PER_SEC));
	set_nwi(seq++, NWI_MODE_OFF, 0);
	ctl_log_len = 0;
	ctl_send_explore(ZWAVE_NODE_ID_BROADCAST, seq++, &sent, body, sizeof(body));
	k_sleep(EXPLORE_SETTLE);
	TEST_ASSERT(ctl_find_explore(ZWAVE_NWK_EXPLORE_INCLUSION, &h, NULL) == NULL,
		    "not disabled");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("nwi_mode");
}

/**
 * 5006 4.5.4.2 and 4.5.5.3: node C, out of the controller's range, joins over node B and leaves
 * the same way.
 */
static void test_network_wide(void)
{
	TEST_START("network_wide");
	before();

	const struct zwave_nwk_rhdr via_b = {.repeaters = 1, .repeater = {NODE_B}};
	const uint8_t nop[] = {ZWAVE_CC_NO_OPERATION};
	uint8_t assign[ASSIGN_ID_LEN] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, NODE_C};
	uint32_t random_home;
	const uint8_t *dl;
	const struct logged *l;
	struct zwave_nwk_rhdr ack;
	struct zwave_nwk_ehdr h;

	/* The other way round than elsewhere: only A and C can be parted. */
	TEST_ASSERT_NO_MSG(zwave_mac_stop(&nwk_b.mac) == 0);
	TEST_ASSERT_NO_MSG(zwave_mac_stop(&nwk_c.mac) == 0);
	TEST_ASSERT_NO_MSG(zwave_nwk_init(&nwk_b, radio_b, &info, &cb) == 0);
	TEST_ASSERT_NO_MSG(zwave_nwk_start(&nwk_b, HOME_ID, NODE_B) == 0);
	TEST_ASSERT_NO_MSG(zwave_nwk_init(&nwk_c, radio_c, &info, &cb) == 0);
	TEST_ASSERT_NO_MSG(zwave_nwk_start(&nwk_c, 0, 0) == 0);
	random_home = zwave_nwk_home_id(&nwk_c);

	zwave_radio_remote_block(radio_a, radio_c, true);
	set_nwi(1, NWI_MODE_ON, 0);
	zwave_mac_set_promiscuous(&ctl, true);
	ctl_log_len = 0;
	TEST_ASSERT_NO_MSG(zwave_nwk_learn_mode(&nwk_c, true) == 0);
	k_sleep(LEARN_CLASSIC);
	k_sleep(SETTLE);

	l = ctl_find_explore(ZWAVE_NWK_EXPLORE_INCLUSION, &h, NULL);
	TEST_ASSERT(l != NULL, "no Inclusion Request over B");
	TEST_ASSERT_NO_MSG(l->f.home_id == random_home);
	TEST_ASSERT_NO_MSG(l->f.src == 0);
	TEST_ASSERT_NO_MSG(l->f.dst == ZWAVE_NODE_ID_BROADCAST);
	TEST_ASSERT_NO_MSG(l->f.ack_req);
	TEST_ASSERT_NO_MSG(h.repeaters == 1);
	TEST_ASSERT_NO_MSG(h.repeater[0] == NODE_B);
	TEST_ASSERT(sys_get_be32(&l->f.payload[ZWAVE_NWK_EHDR_LEN]) == HOME_ID, "network not told");
	dl = &l->f.payload[ZWAVE_NWK_EHDR_LEN + ZWAVE_NWK_EHDR_HOME_LEN];
	TEST_ASSERT_NO_MSG(dl[DL_CMD] == ZWAVE_CMD_NODE_INFO);

	/* Assign IDs over B on the random HomeID, acknowledged on the new one. */
	ctl_log_len = 0;
	sys_put_be32(HOME_ID, &assign[ASSIGN_ID_HOME]);
	TEST_ASSERT_NO_MSG(zwave_mac_set_address(&ctl, random_home, CTL) == 0);
	ctl_send_routed(ZWAVE_NODE_ID_UNINIT, &via_b, assign, sizeof(assign));
	TEST_ASSERT_NO_MSG(zwave_mac_set_address(&ctl, HOME_ID, CTL) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(zwave_nwk_node_id(&nwk_c) == NODE_C);
	TEST_ASSERT_NO_MSG(zwave_nwk_home_id(&nwk_c) == HOME_ID);
	l = ctl_find_routed(ZWAVE_NODE_ID_UNINIT);
	TEST_ASSERT(l != NULL, "Assign IDs not acknowledged");
	TEST_ASSERT_NO_MSG(l->f.home_id == HOME_ID);
	TEST_ASSERT_NO_MSG(l->f.dst == CTL);
	TEST_ASSERT_NO_MSG(zwave_nwk_rhdr_decode(l->f.payload, l->f.payload_len, false, &ack) > 0);
	TEST_ASSERT_NO_MSG(ack.r_ack && ack.reply);
	ctl_log_len = 0;
	ctl_send_routed(NODE_C, &via_b, nop, sizeof(nop));
	k_sleep(SETTLE);
	TEST_ASSERT(ctl_find_routed(NODE_C) != NULL, "not reached as a member");

	/* Out again: an Exclude Request instead of the NIF, answered with Assign IDs of 0. */
	(void)zwave_nwk_learn_mode(&nwk_c, false);
	ctl_log_len = 0;
	last_event_c = -1;
	TEST_ASSERT_NO_MSG(zwave_nwk_learn_mode(&nwk_c, true) == 0);
	k_sleep(LEARN_CLASSIC);
	k_sleep(SETTLE);
	l = ctl_find_explore(ZWAVE_NWK_EXPLORE_NORMAL, &h, NULL);
	TEST_ASSERT(l != NULL, "no Exclude Request over B");
	TEST_ASSERT_NO_MSG(l->f.src == NODE_C);
	TEST_ASSERT_NO_MSG(l->f.dst == ZWAVE_NODE_ID_BROADCAST);
	TEST_ASSERT_NO_MSG(l->f.payload[ZWAVE_NWK_EHDR_LEN + DL_CMD] == ZWAVE_CMD_EXCLUDE_REQUEST);

	ctl_log_len = 0;
	memset(&assign[ASSIGN_ID_NODE], 0, sizeof(assign) - ASSIGN_ID_NODE);
	ctl_send_routed(NODE_C, &via_b, assign, sizeof(assign));
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(last_event_c == ZWAVE_NWK_EVT_EXCLUDED);
	TEST_ASSERT_NO_MSG(zwave_nwk_node_id(&nwk_c) == 0);
	l = ctl_find_routed(NODE_C);
	TEST_ASSERT(l != NULL, "exclusion not acknowledged");
	TEST_ASSERT_NO_MSG(l->f.home_id == HOME_ID);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("network_wide");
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
static void test_fl_node(void)
{
	TEST_START("fl_node");
	before();

	const struct zwave_nwk_rhdr h = {.repeaters = 1, .repeater = {NODE_B}};
	const uint8_t basic_set[] = {0x20, 0x01, 0x00};
	struct zwave_nwk_ehdr eh;

	TEST_ASSERT_NO_MSG(zwave_mac_stop(&nwk_b.mac) == 0);
	TEST_ASSERT_NO_MSG(zwave_nwk_init(&nwk_b, radio_b, &fl_info, &cb) == 0);
	TEST_ASSERT_NO_MSG(zwave_nwk_start(&nwk_b, 0, 0) == 0);
	k_msleep(FL_AWAKE_MS);
	include_b();
	TEST_ASSERT_NO_MSG(b_answers());

	/* Awake, it still does not repeat. */
	zwave_radio_remote_block(radio_a, radio_c, true);
	ctl_send_routed(NODE_C, &h, basic_set, sizeof(basic_set));
	k_sleep(SETTLE);
	TEST_ASSERT(app_c_count == 0, "an FL node repeated");
	ctl_send_explore(NODE_NONE, 1, &normal, basic_set, sizeof(basic_set));
	k_sleep(EXPLORE_SETTLE);
	TEST_ASSERT(ctl_find_explore(ZWAVE_NWK_EXPLORE_NORMAL, &eh, NULL) == NULL,
		    "an FL node repeated an Explore Frame");
	zwave_radio_remote_block(radio_a, radio_c, false);

	k_msleep(FL_AWAKE_MS);
	TEST_ASSERT(!b_answers(), "awake");
	TEST_ASSERT_NO_MSG(
		zwave_radio_tx_beam(
			radio_c, 0,
			&(struct zwave_radio_beam){.node_id = NODE_B, .home_id_hash = HOME_ID_HASH},
			BEAM_LONG_MS) == 0);
	TEST_ASSERT_NO_MSG(b_answers());

	zwave_nwk_keep_awake(&nwk_b, true);
	k_msleep(FL_AWAKE_MS);
	TEST_ASSERT(b_answers(), "asleep though kept awake");
	zwave_nwk_keep_awake(&nwk_b, false);
	k_msleep(FL_AWAKE_MS);
	TEST_ASSERT_NO_MSG(!b_answers());

	TEST_ASSERT_NO_MSG(zwave_nwk_learn_mode(&nwk_b, true) == 0);
	k_msleep(FL_AWAKE_MS);
	TEST_ASSERT(b_answers(), "asleep in learn mode");
	TEST_ASSERT_NO_MSG(zwave_nwk_learn_mode(&nwk_b, false) == 0);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("fl_node");
}

static const struct bst_test_instance nwk_tests[] = {
	{.test_id = "classic_inclusion", .test_main_f = test_classic_inclusion},
	{.test_id = "request_nif", .test_main_f = test_request_nif},
	{.test_id = "classic_exclusion", .test_main_f = test_classic_exclusion},
	{.test_id = "foreign_exclusion", .test_main_f = test_foreign_exclusion},
	{.test_id = "assign_id_ignored", .test_main_f = test_assign_id_ignored},
	{.test_id = "half_exclusion", .test_main_f = test_half_exclusion},
	{.test_id = "presentation_included", .test_main_f = test_presentation_included},
	{.test_id = "find_nodes_invalid", .test_main_f = test_find_nodes_invalid},
	{.test_id = "learn_timeout", .test_main_f = test_learn_timeout},
	{.test_id = "learn_restart", .test_main_f = test_learn_restart},
	{.test_id = "inclusion_interrupted", .test_main_f = test_inclusion_interrupted},
	{.test_id = "inclusion_learn_again", .test_main_f = test_inclusion_learn_again},
	{.test_id = "application_frames", .test_main_f = test_application_frames},
	{.test_id = "repeat", .test_main_f = test_repeat},
	{.test_id = "ch3_cca", .test_main_f = test_ch3_cca},
	{.test_id = "ch3", .test_main_f = test_ch3},
	{.test_id = "sequence_number", .test_main_f = test_sequence_number},
	{.test_id = "return_route", .test_main_f = test_return_route},
	{.test_id = "return_route_forms", .test_main_f = test_return_route_forms},
	{.test_id = "multicast", .test_main_f = test_multicast},
	{.test_id = "priority_route", .test_main_f = test_priority_route},
	{.test_id = "lost", .test_main_f = test_lost},
	{.test_id = "suc_kept", .test_main_f = test_suc_kept},
	{.test_id = "explore_header", .test_main_f = test_explore_header},
	{.test_id = "explore_destination", .test_main_f = test_explore_destination},
	{.test_id = "explore_repeat", .test_main_f = test_explore_repeat},
	{.test_id = "explore_repeat_several", .test_main_f = test_explore_repeat_several},
	{.test_id = "slower_direct", .test_main_f = test_slower_direct},
	{.test_id = "slower_route", .test_main_f = test_slower_route},
	{.test_id = "explore_route", .test_main_f = test_explore_route},
	{.test_id = "busy_channel", .test_main_f = test_busy_channel},
	{.test_id = "nwi_mode", .test_main_f = test_nwi_mode},
	{.test_id = "network_wide", .test_main_f = test_network_wide},
	{.test_id = "fl_node", .test_main_f = test_fl_node},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_nwk_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, nwk_tests);
}
