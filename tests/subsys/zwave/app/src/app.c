/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Application layer tests after 5046: the command classes of a Z-Wave Plus v2 Binary
 *	  Switch.
 *
 * Radio B carries the node under test, included as NodeID 2. Radios A and C carry nodes
 * scripted by the test on bare MACs: the controller (NodeID 1) and another node (NodeID 3).
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>
#include <zephyr/zwave/app.h>

/** HomeID of the network. */
#define HOME_ID      0xC0FFEE01
/** NodeID of the controller, on radio A. */
#define CTL          1
/** NodeID of the node under test, on radio B. */
#define DUT          2
/** NodeID of the other scripted node, on radio C. */
#define OTHER        3
/** EU channel F2, the R1/R2 channel (5005 Table 3.1). */
#define EU_CH_R1_R2  1
/** How long the node may take to answer. */
#define SETTLE       K_MSEC(200)
/** Most frames a scripted node records. */
#define MAX_LOG      16
/** Generic Device Class: Binary Switch (5046 clause 7.3.5.9.1). */
#define GENERIC_SWITCH 0x10

static const struct device *const radio_a = DEVICE_DT_GET(DT_NODELABEL(radio_a));
static const struct device *const radio_b = DEVICE_DT_GET(DT_NODELABEL(radio_b));
static const struct device *const radio_c = DEVICE_DT_GET(DT_NODELABEL(radio_c));

/** A frame a scripted node received, with a copy of its payload. */
struct logged {
	/** Source NodeID. */
	uint8_t src;
	/** Payload length. */
	uint8_t len;
	/** Copy of the payload. */
	uint8_t data[ZWAVE_RADIO_MAX_FRAME_SIZE];
};

/** A scripted node on a bare MAC. */
struct peer {
	struct zwave_mac mac;
	struct logged log[MAX_LOG];
	size_t log_len;
	uint8_t seq;
};

static struct peer ctl, other;

static const struct zwave_app_info info = {
	.generic = GENERIC_SWITCH,
	.specific = 0x00,
	.role_type = ZWAVE_PLUS_ROLE_END_NODE_ALWAYS_ON,
	.installer_icon = 0x0701,
	.user_icon = 0x0700,
	.manufacturer_id = 0x1234,
	.product_type_id = 0x0001,
	.product_id = 0x0002,
	.fw_version = 1,
	.fw_sub_version = 2,
	.hw_version = 3,
};

/** Switch state set by the stack, or -1. */
static int switch_cb_state;
/** Times the Identify indicator was turned on. */
static int identify_ons;

static void on_switch(bool on)
{
	switch_cb_state = on;
}

static void on_identify(bool on)
{
	identify_ons += on;
}

static const struct zwave_app_cb cb = {.switch_set = on_switch, .identify = on_identify};

/** Scripted node MAC callback: record everything. */
static void peer_rx(struct zwave_mac *mac, const struct zwave_mac_frame *f, void *user_data)
{
	struct peer *p = user_data;

	ARG_UNUSED(mac);

	if (p->log_len < MAX_LOG) {
		struct logged *l = &p->log[p->log_len++];

		l->src = f->src;
		l->len = f->payload_len;
		memcpy(l->data, f->payload, f->payload_len);
	}
}

/**
 * @brief Send a command from a scripted node to the node under test and let it answer.
 *
 * @param p Sender.
 * @param dst Destination: DUT or broadcast.
 * @param data The command.
 * @param len Its length.
 */
static void send_from(struct peer *p, uint8_t dst, const uint8_t *data, uint8_t len)
{
	const struct zwave_mac_tx tx = {
		.dst = dst,
		.seq = (p->seq++ % 0xF) + 1,
		.ack_req = dst != ZWAVE_NODE_ID_BROADCAST,
		.channel = EU_CH_R1_R2,
		.rate = ZWAVE_RADIO_RATE_R2,
		.payload = data,
		.payload_len = len,
	};

	p->log_len = 0;
	zassert_ok(zwave_mac_send(&p->mac, &tx));
	k_sleep(SETTLE);
}

/** Send from the controller. */
#define CTL_SEND(...)                                                                          \
	do {                                                                                   \
		const uint8_t cmd_[] = {__VA_ARGS__};                                          \
		send_from(&ctl, DUT, cmd_, sizeof(cmd_));                                      \
	} while (0)

/**
 * @brief Find a frame a scripted node got from the node under test that starts with @p data.
 *
 * @param p The scripted node.
 * @param data Expected start.
 * @param len Its length.
 * @return The frame, or NULL.
 */
static const struct logged *find(const struct peer *p, const uint8_t *data, uint8_t len)
{
	for (size_t i = 0; i < p->log_len; i++) {
		const struct logged *l = &p->log[i];

		if (l->src == DUT && l->len >= len && memcmp(l->data, data, len) == 0) {
			return l;
		}
	}

	return NULL;
}

/** Assert that a scripted node got exactly this frame. */
#define EXPECT(p, ...)                                                                         \
	do {                                                                                   \
		const uint8_t exp_[] = {__VA_ARGS__};                                          \
		const struct logged *l_ = find(p, exp_, sizeof(exp_));                         \
		zassert_not_null(l_, "no frame starting %02x %02x", exp_[0], exp_[1]);         \
		zassert_equal(l_->len, sizeof(exp_), "length %u", l_->len);                    \
	} while (0)

/** Assert that a scripted node got no frame starting with these bytes. */
#define EXPECT_NONE(p, ...)                                                                    \
	do {                                                                                   \
		const uint8_t exp_[] = {__VA_ARGS__};                                          \
		zassert_is_null(find(p, exp_, sizeof(exp_)));                                  \
	} while (0)

/** Start a scripted node. */
static void peer_start(struct peer *p, const struct device *radio, uint8_t node_id)
{
	p->log_len = 0;
	zassert_ok(zwave_mac_init(&p->mac, radio, peer_rx, p));
	zassert_ok(zwave_mac_set_address(&p->mac, HOME_ID, node_id));
	zassert_ok(zwave_mac_start(&p->mac));
}

static void before(void *fixture)
{
	ARG_UNUSED(fixture);

	zwave_radio_stop(radio_a);
	zwave_radio_stop(radio_b);
	zwave_radio_stop(radio_c);
	k_sleep(SETTLE);
	peer_start(&ctl, radio_a, CTL);
	peer_start(&other, radio_c, OTHER);
	zassert_ok(zwave_app_init(radio_b, &info, &cb));
	zassert_ok(zwave_app_start(HOME_ID, DUT));
	switch_cb_state = -1;
	identify_ons = 0;
}

ZTEST_SUITE(zwave_app, NULL, NULL, before, NULL, NULL);

/** The NIF lists Z-Wave Plus Info first and leaves Basic out (5046 clauses 3.2.53.1.1, 2.2.14.1.1). */
ZTEST(zwave_app, test_nif)
{
	static const uint8_t must[] = {0x6C, 0x85, 0x8E, 0x59, 0x72, 0x73, 0x86, 0x87, 0x25, 0x5A};
	const struct logged *l;

	CTL_SEND(0x01, 0x02); /* Request Node Information Frame */
	l = find(&ctl, (const uint8_t[]){0x01, 0x01}, 2);
	zassert_not_null(l);
	zassert_equal(l->data[5], GENERIC_SWITCH);
	zassert_equal(l->data[6], 0x00);
	zassert_equal(l->data[7], 0x5E, "Z-Wave Plus Info not first");
	zassert_is_null(memchr(&l->data[7], 0x20, l->len - 7), "Basic advertised");
	for (size_t i = 0; i < sizeof(must); i++) {
		zassert_not_null(memchr(&l->data[7], must[i], l->len - 7), "%02x missing", must[i]);
	}
}

ZTEST(zwave_app, test_zwave_plus_info)
{
	CTL_SEND(0x5E, 0x01);
	EXPECT(&ctl, 0x5E, 0x02, 0x02, 0x05, 0x00, 0x07, 0x01, 0x07, 0x00);
}

ZTEST(zwave_app, test_version)
{
	CTL_SEND(0x86, 0x11);
	EXPECT(&ctl, 0x86, 0x12, 0x06, 0x00, 0x01, 1, 2, 3, 0);
	CTL_SEND(0x86, 0x13, 0x20);
	EXPECT(&ctl, 0x86, 0x14, 0x20, 2);
	CTL_SEND(0x86, 0x13, 0x86);
	EXPECT(&ctl, 0x86, 0x14, 0x86, 3);
	CTL_SEND(0x86, 0x13, 0x8E);
	EXPECT(&ctl, 0x86, 0x14, 0x8E, 3);
	CTL_SEND(0x86, 0x13, 0x31); /* not supported */
	EXPECT(&ctl, 0x86, 0x14, 0x31, 0);
	CTL_SEND(0x86, 0x15);
	EXPECT(&ctl, 0x86, 0x16, 0x03);
}

ZTEST(zwave_app, test_manufacturer_specific)
{
	const struct logged *l;

	CTL_SEND(0x72, 0x04);
	EXPECT(&ctl, 0x72, 0x05, 0x12, 0x34, 0x00, 0x01, 0x00, 0x02);
	CTL_SEND(0x72, 0x06, 0x00);
	l = find(&ctl, (const uint8_t[]){0x72, 0x07, 0x01}, 3);
	zassert_not_null(l);
	zassert_equal(l->data[3] >> 5, 1, "not binary");
	zassert_true((l->data[3] & 0x1F) > 0);
	zassert_equal(l->len, 4 + (l->data[3] & 0x1F));
}

ZTEST(zwave_app, test_binary_switch_and_basic)
{
	CTL_SEND(0x25, 0x01, 0xFF);
	zassert_equal(switch_cb_state, 1);
	CTL_SEND(0x25, 0x02);
	EXPECT(&ctl, 0x25, 0x03, 0xFF, 0xFF, 0x00);
	CTL_SEND(0x20, 0x01, 0x00); /* Basic Set maps to Binary Switch Set */
	zassert_equal(switch_cb_state, 0);
	CTL_SEND(0x20, 0x02);
	EXPECT(&ctl, 0x20, 0x03, 0x00, 0x00, 0x00);
	CTL_SEND(0x25, 0x01, 0x32, 0x05); /* 1..99 is on; the Duration is accepted */
	zassert_equal(switch_cb_state, 1);
	switch_cb_state = -1;
	CTL_SEND(0x25, 0x01, 0x80); /* reserved: ignored */
	zassert_equal(switch_cb_state, -1);
	zassert_true(zwave_app_switch_get());
}

/** Lifeline reports after 5046 clause 7.2.6.3.2. */
ZTEST(zwave_app, test_lifeline_reports)
{
	CTL_SEND(0x85, 0x01, 0x01, CTL); /* Association Set: Lifeline to the controller */
	CTL_SEND(0x85, 0x02, 0x01);
	EXPECT(&ctl, 0x85, 0x03, 0x01, CONFIG_ZWAVE_APP_LIFELINE_NODES, 0x00, CTL);

	/* The sole Lifeline destination sent the Set: no report. */
	CTL_SEND(0x25, 0x01, 0xFF);
	EXPECT_NONE(&ctl, 0x25, 0x03);

	/* Another node sent it: the Lifeline gets a report. */
	ctl.log_len = 0;
	send_from(&other, DUT, (const uint8_t[]){0x25, 0x01, 0x00}, 3);
	EXPECT(&ctl, 0x25, 0x03, 0x00, 0x00, 0x00);

	/* Broadcast: no report. */
	ctl.log_len = 0;
	send_from(&other, ZWAVE_NODE_ID_BROADCAST, (const uint8_t[]){0x25, 0x01, 0xFF}, 3);
	zassert_equal(switch_cb_state, 1);
	EXPECT_NONE(&ctl, 0x25, 0x03);

	/* A local change is always reported. */
	ctl.log_len = 0;
	zwave_app_switch_update(false);
	k_sleep(SETTLE);
	EXPECT(&ctl, 0x25, 0x03, 0x00, 0x00, 0x00);
}

ZTEST(zwave_app, test_multi_channel_association)
{
	/* NodeID destination 1, End Point destination 3.1. */
	CTL_SEND(0x8E, 0x01, 0x01, CTL, 0x00, OTHER, 0x01);
	CTL_SEND(0x8E, 0x02, 0x01);
	EXPECT(&ctl, 0x8E, 0x03, 0x01, CONFIG_ZWAVE_APP_LIFELINE_NODES, 0x00, CTL, 0x00, OTHER,
	       0x01);
	/* Association Get shows only the NodeID destinations. */
	CTL_SEND(0x85, 0x02, 0x01);
	EXPECT(&ctl, 0x85, 0x03, 0x01, CONFIG_ZWAVE_APP_LIFELINE_NODES, 0x00, CTL);
	CTL_SEND(0x8E, 0x05);
	EXPECT(&ctl, 0x8E, 0x06, 0x01);

	/* The End Point destination gets Multi Channel encapsulated reports. */
	other.log_len = 0;
	zwave_app_switch_update(true);
	k_sleep(SETTLE);
	EXPECT(&other, 0x60, 0x0D, 0x00, 0x01, 0x25, 0x03, 0xFF, 0xFF, 0x00);

	/* Association Remove leaves End Point destinations alone. */
	CTL_SEND(0x85, 0x04, 0x01);
	CTL_SEND(0x8E, 0x02, 0x01);
	EXPECT(&ctl, 0x8E, 0x03, 0x01, CONFIG_ZWAVE_APP_LIFELINE_NODES, 0x00, 0x00, OTHER, 0x01);
	CTL_SEND(0x8E, 0x04, 0x01, 0x00, OTHER, 0x01);
	CTL_SEND(0x8E, 0x02, 0x01);
	EXPECT(&ctl, 0x8E, 0x03, 0x01, CONFIG_ZWAVE_APP_LIFELINE_NODES, 0x00);

	/* Remove with no Grouping Identifier clears every group. */
	CTL_SEND(0x8E, 0x01, 0x01, CTL, OTHER);
	CTL_SEND(0x8E, 0x04);
	CTL_SEND(0x85, 0x02, 0x01);
	EXPECT(&ctl, 0x85, 0x03, 0x01, CONFIG_ZWAVE_APP_LIFELINE_NODES, 0x00);
}

ZTEST(zwave_app, test_association_group_info)
{
	const struct logged *l;

	CTL_SEND(0x59, 0x01, 0x01);
	EXPECT(&ctl, 0x59, 0x02, 0x01, 8, 'L', 'i', 'f', 'e', 'l', 'i', 'n', 'e');
	CTL_SEND(0x59, 0x03, 0x40, 0x00); /* List Mode */
	EXPECT(&ctl, 0x59, 0x04, 0x81, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00);
	CTL_SEND(0x59, 0x03, 0x00, 0x07); /* unsupported group: group 1 */
	EXPECT(&ctl, 0x59, 0x04, 0x01, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00);
	CTL_SEND(0x59, 0x05, 0x00, 0x01);
	l = find(&ctl, (const uint8_t[]){0x59, 0x06, 0x01, 6}, 4);
	zassert_not_null(l);
	zassert_equal(l->len, 10);
	/* Binary Switch Report, Device Reset Locally Notification, Indicator Report (5032). */
	for (int i = 4; i < 10; i += 2) {
		uint16_t c = l->data[i] << 8 | l->data[i + 1];

		zassert_true(c == 0x2503 || c == 0x5A01 || c == 0x8703, "%04x", c);
	}
}

ZTEST(zwave_app, test_supervision)
{
	CTL_SEND(0x6C, 0x01, 0x05, 0x03, 0x25, 0x01, 0xFF);
	EXPECT(&ctl, 0x6C, 0x02, 0x05, 0xFF, 0x00);
	zassert_equal(switch_cb_state, 1);

	/* Same Session ID again: ignored. */
	switch_cb_state = -1;
	CTL_SEND(0x6C, 0x01, 0x05, 0x03, 0x25, 0x01, 0x00);
	EXPECT_NONE(&ctl, 0x6C, 0x02);
	zassert_equal(switch_cb_state, -1);

	/* Unsupported command. */
	CTL_SEND(0x6C, 0x01, 0x06, 0x02, 0x31, 0x01);
	EXPECT(&ctl, 0x6C, 0x02, 0x06, 0x00, 0x00);
	/* Rejected value. */
	CTL_SEND(0x6C, 0x01, 0x07, 0x03, 0x25, 0x01, 0x80);
	EXPECT(&ctl, 0x6C, 0x02, 0x07, 0x02, 0x00);
}

ZTEST(zwave_app, test_indicator_identify)
{
	CTL_SEND(0x87, 0x04, 0x00);
	EXPECT(&ctl, 0x87, 0x05, 0x50, 0x00, 0x01, 0x38);
	CTL_SEND(0x87, 0x04, 0x30); /* unsupported */
	EXPECT(&ctl, 0x87, 0x05, 0x00, 0x00, 0x00);

	/* Three 0.2 s On/Off periods. */
	CTL_SEND(0x87, 0x01, 0x00, 0x03, 0x50, 0x03, 0x02, 0x50, 0x04, 0x03, 0x50, 0x05, 0x00);
	CTL_SEND(0x87, 0x02, 0x50);
	zassert_not_null(find(&ctl, (const uint8_t[]){0x87, 0x03}, 2));
	k_sleep(K_MSEC(800));
	zassert_equal(identify_ons, 3);
	CTL_SEND(0x87, 0x02, 0x50);
	EXPECT(&ctl, 0x87, 0x03, 0x00, 0x03, 0x50, 0x03, 0x00, 0x50, 0x04, 0x00, 0x50, 0x05, 0x00);
	CTL_SEND(0x87, 0x02, 0x30);
	EXPECT(&ctl, 0x87, 0x03, 0x00, 0x01, 0x30, 0x00, 0x00);
}

ZTEST(zwave_app, test_powerlevel)
{
	int nops = 0;

	CTL_SEND(0x73, 0x01, 0x05, 0x02); /* -5 dB for 2 s */
	CTL_SEND(0x73, 0x02);
	EXPECT(&ctl, 0x73, 0x03, 0x05, 0x02);
	k_sleep(K_MSEC(2000));
	CTL_SEND(0x73, 0x02);
	EXPECT(&ctl, 0x73, 0x03, 0x00, 0x00);

	/* Three test frames to the controller, then the result unasked. */
	CTL_SEND(0x73, 0x04, CTL, 0x00, 0x00, 0x03);
	k_sleep(SETTLE);
	for (size_t i = 0; i < ctl.log_len; i++) {
		nops += ctl.log[i].len == 1 && ctl.log[i].data[0] == 0x00;
	}
	zassert_equal(nops, 3);
	EXPECT(&ctl, 0x73, 0x06, CTL, 0x01, 0x00, 0x03);
	CTL_SEND(0x73, 0x05);
	EXPECT(&ctl, 0x73, 0x06, CTL, 0x01, 0x00, 0x03);
}

ZTEST(zwave_app, test_device_reset_locally)
{
	CTL_SEND(0x85, 0x01, 0x01, CTL);
	ctl.log_len = 0;
	zassert_ok(zwave_app_reset_locally());
	EXPECT(&ctl, 0x5A, 0x01);
	zassert_equal(zwave_nwk_node_id(zwave_app_nwk()), 0);
}
