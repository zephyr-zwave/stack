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
#include <bootutil/image.h>
#include <zephyr/dfu/mcuboot.h>
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/ztest.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/zwave/app.h>

#include "app_internal.h"
#include "s2_crypto.h"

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
	.firmware_id = 0x5678,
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

/** What the node under test stores. */
static const char *const stored_keys[] = {"zwave/id", "zwave/routes", "zwave/lifeline",
					  "zwave/s2"};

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
	/* Each test starts with nothing stored. */
	for (size_t i = 0; i < ARRAY_SIZE(stored_keys); i++) {
		(void)settings_delete(stored_keys[i]);
	}
	zassert_ok(zwave_app_start(HOME_ID, DUT));
	switch_cb_state = -1;
	identify_ons = 0;
}

ZTEST_SUITE(zwave_app, NULL, NULL, before, NULL, NULL);

/** The NIF lists Z-Wave Plus Info first, Basic not (5046 clauses 3.2.53.1.1, 2.2.14.1.1). */
ZTEST(zwave_app, test_nif)
{
	static const uint8_t must[] = {0x55, 0x9F, 0x6C, 0x85, 0x8E, 0x59,
				       0x72, 0x73, 0x86, 0x87, 0x25, 0x5A, 0x7A};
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
	CTL_SEND(0x86, 0x13, 0x55);
	EXPECT(&ctl, 0x86, 0x14, 0x55, 2);
	CTL_SEND(0x86, 0x13, 0x9F);
	EXPECT(&ctl, 0x86, 0x14, 0x9F, 2);
	CTL_SEND(0x86, 0x13, 0x7A);
	EXPECT(&ctl, 0x86, 0x14, 0x7A, 8);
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

/** Transport Service FCS initial value (G.9959 Table 10-1). */
#define TS_FCS_INIT 0x1D0F
/** Segment payload the tests send. */
#define TS_SEG      39
/** Time for a segment to arrive and be answered. */
#define TS_SETTLE   K_MSEC(50)
/** A little longer than aSarTransferTimeoutR2. */
#define TS_RX_WAIT  K_MSEC(900)
/** A little longer than aSarSegmentCompleteTimeoutR2. */
#define TS_TX_WAIT  K_MSEC(1100)

/** A 100-byte datagram, 3 segments: Supervision Get (Session 5) of Basic Set 0xFF, padded. */
static uint8_t datagram[100];

static void datagram_init(void)
{
	static const uint8_t head[] = {0x6C, 0x01, 0x05, 0x03, 0x20, 0x01, 0xFF};

	for (size_t i = 0; i < sizeof(datagram); i++) {
		datagram[i] = i;
	}
	memcpy(datagram, head, sizeof(head));
}

/** Send the segment of @ref datagram at @p off from the controller, without clearing its log. */
static void send_segment(uint8_t sid, uint16_t off, bool bad_fcs)
{
	uint8_t f[TS_SEG + 7];
	uint8_t plen = MIN(TS_SEG, sizeof(datagram) - off);
	uint8_t n = 0;

	f[n++] = 0x55;
	f[n++] = off == 0 ? 0xC0 : 0xE0;
	f[n++] = sizeof(datagram);
	f[n++] = sid << 4;
	if (off != 0) {
		f[n++] = off;
	}
	memcpy(&f[n], &datagram[off], plen);
	n += plen;
	sys_put_be16(crc16_itu_t(TS_FCS_INIT, f, n) ^ (bad_fcs ? 1 : 0), &f[n]);
	n += 2;

	const struct zwave_mac_tx tx = {
		.dst = DUT,
		.seq = (ctl.seq++ % 0xF) + 1,
		.ack_req = true,
		.channel = EU_CH_R1_R2,
		.rate = ZWAVE_RADIO_RATE_R2,
		.payload = f,
		.payload_len = n,
	};

	zassert_ok(zwave_mac_send(&ctl.mac, &tx));
	k_sleep(TS_SETTLE);
}

/** Frames from the node under test that start with these bytes. */
static int count(const struct peer *p, const uint8_t *data, uint8_t len)
{
	int n = 0;

	for (size_t i = 0; i < p->log_len; i++) {
		n += p->log[i].src == DUT && p->log[i].len >= len &&
		     memcmp(p->log[i].data, data, len) == 0;
	}

	return n;
}

/** The FCS test vector of G.9959 Figure 10-4. */
ZTEST(zwave_app, test_transport_service_fcs)
{
	static const uint8_t frame[] = {0xC2, 0xA2, 0x15, 0x0D, 0x03, 0x03, 0x02, 0x0B, 0x01};

	zassert_equal(crc16_itu_t(TS_FCS_INIT, frame, sizeof(frame)), 0x2C66);
}

/** All segments arrive (5046 clause 4.2.11.2.1); a repeat of the last is completed again. */
ZTEST(zwave_app, test_transport_service_receive)
{
	datagram_init();
	ctl.log_len = 0;
	send_segment(3, 0, false);
	send_segment(3, 39, false);
	zassert_equal(count(&ctl, (const uint8_t[]){0x55}, 1), 0, "answered early");
	send_segment(3, 78, false);
	EXPECT(&ctl, 0x55, 0xE8, 0x30);
	EXPECT(&ctl, 0x6C, 0x02, 0x05, 0xFF, 0x00);
	zassert_equal(switch_cb_state, 1);

	/* Segment Complete lost (5046 clause 4.2.11.2.5): no second delivery. */
	ctl.log_len = 0;
	send_segment(3, 78, false);
	EXPECT(&ctl, 0x55, 0xE8, 0x30);
	zassert_equal(count(&ctl, (const uint8_t[]){0x6C, 0x02}, 2), 0);
}

/** A lost or corrupted middle segment is requested (5046 clause 4.2.11.2.3). */
ZTEST(zwave_app, test_transport_service_lost_segment)
{
	datagram_init();
	ctl.log_len = 0;
	send_segment(4, 0, false);
	send_segment(4, 39, true);
	send_segment(4, 78, false);
	EXPECT(&ctl, 0x55, 0xC8, 0x40, 39);
	zassert_equal(switch_cb_state, -1);
	ctl.log_len = 0;
	send_segment(4, 39, false);
	EXPECT(&ctl, 0x55, 0xE8, 0x40);
	zassert_equal(switch_cb_state, 1);
}

/** Without the First Segment there is no session: Segment Wait (5046 clause 4.2.11.2.2). */
ZTEST(zwave_app, test_transport_service_lost_first)
{
	datagram_init();
	ctl.log_len = 0;
	send_segment(5, 0, true);
	send_segment(5, 39, false);
	EXPECT(&ctl, 0x55, 0xF0, 0x00);
}

/** A lost last segment is requested after the timeout, then the datagram is dropped (5046
 * clause 4.2.11.2.4).
 */
ZTEST(zwave_app, test_transport_service_lost_last)
{
	datagram_init();
	ctl.log_len = 0;
	send_segment(6, 0, false);
	send_segment(6, 39, false);
	k_sleep(TS_RX_WAIT);
	EXPECT(&ctl, 0x55, 0xC8, 0x60, 78);
	k_sleep(TS_RX_WAIT);
	ctl.log_len = 0;
	send_segment(6, 78, false);
	EXPECT(&ctl, 0x55, 0xF0, 0x00);
	zassert_equal(switch_cb_state, -1);
}

/** A segment from another node during a transfer gets Segment Wait with the pending count. */
ZTEST(zwave_app, test_transport_service_busy)
{
	static const uint8_t first[] = {0x55, 0xC0, 0x40, 0x10, 0xAA};
	uint8_t f[sizeof(first) + 2];

	datagram_init();
	ctl.log_len = 0;
	send_segment(7, 0, false);
	memcpy(f, first, sizeof(first));
	sys_put_be16(crc16_itu_t(TS_FCS_INIT, f, sizeof(first)), &f[sizeof(first)]);
	send_from(&other, DUT, f, sizeof(f));
	EXPECT(&other, 0x55, 0xF0, 0x02);
}

/** Collect the segments the node sent to the controller and check them against @p data. */
static void check_sent(const uint8_t *data, uint8_t len, uint8_t *sid)
{
	uint8_t got[sizeof(datagram)] = {0};
	int segments = 0;

	for (size_t i = 0; i < ctl.log_len; i++) {
		const struct logged *l = &ctl.log[i];
		bool first = l->data[1] == 0xC0;
		uint8_t hdr = first ? 4 : 5;
		uint16_t off = first ? 0 : l->data[4];

		if (l->src != DUT || l->data[0] != 0x55 || (l->data[1] & 0xD8) != 0xC0) {
			continue;
		}
		zassert_equal(sys_get_be16(&l->data[l->len - 2]),
			      crc16_itu_t(TS_FCS_INIT, l->data, l->len - 2), "bad FCS");
		zassert_equal(l->data[2], len);
		zassert_true(l->len - hdr - 2 <= TS_SEG);
		memcpy(&got[off], &l->data[hdr], l->len - hdr - 2);
		*sid = l->data[3] >> 4;
		segments++;
	}
	zassert_equal(segments, 3);
	zassert_mem_equal(got, data, len);
}

/** A long command is segmented; requests are answered and the last segment is sent again
 * once without Segment Complete (5046 clauses 4.2.11.2.3 to 4.2.11.2.5).
 */
ZTEST(zwave_app, test_transport_service_send)
{
	uint8_t sid = 0;

	datagram_init();
	ctl.log_len = 0;
	zassert_ok(zwave_cc_send(CTL, ZWAVE_SEC_NONE, datagram, sizeof(datagram)));
	k_sleep(SETTLE);
	check_sent(datagram, sizeof(datagram), &sid);
	zassert_equal(zwave_cc_send(CTL, ZWAVE_SEC_NONE, datagram, sizeof(datagram)), -EBUSY);

	CTL_SEND(0x55, 0xC8, sid << 4, 39);
	zassert_equal(count(&ctl, (const uint8_t[]){0x55, 0xE0, sizeof(datagram), sid << 4, 39}, 5),
		      1);
	CTL_SEND(0x55, 0xE8, sid << 4);
	zassert_ok(zwave_cc_send(CTL, ZWAVE_SEC_NONE, datagram, sizeof(datagram)));
	k_sleep(SETTLE);
	check_sent(datagram, sizeof(datagram), &sid);

	ctl.log_len = 0;
	k_sleep(TS_TX_WAIT);
	zassert_equal(count(&ctl, (const uint8_t[]){0x55, 0xE0, sizeof(datagram), sid << 4, 78}, 5),
		      1);
	k_sleep(TS_TX_WAIT);
	zassert_ok(zwave_cc_send(CTL, ZWAVE_SEC_NONE, datagram, 10), "short ones unsegmented");
	zassert_ok(zwave_cc_send(CTL, ZWAVE_SEC_NONE, datagram, sizeof(datagram)),
		   "did not give up after one retry");
	k_sleep(SETTLE);
	CTL_SEND(0x55, 0xE8, (sid + 1) << 4);
}

/** What the node under test has in flash. */
struct stored {
	/** HomeID, then NodeID. */
	uint8_t id[5];
	/** Bytes of Lifeline destinations. */
	size_t lifeline_len;
};

static int read_stored(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg,
		       void *param)
{
	struct stored *s = param;

	if (settings_name_steq(key, "id", NULL) && len == sizeof(s->id)) {
		zassert_equal(read_cb(cb_arg, s->id, len), len);
	} else if (settings_name_steq(key, "lifeline", NULL)) {
		s->lifeline_len = len;
	}

	return 0;
}

/** Read what the node under test has in flash. */
static struct stored flash_contents(void)
{
	struct stored s = {0};

	zassert_ok(settings_load_subtree_direct("zwave", read_stored, &s));

	return s;
}

/** Reboot the node under test: initialize it again and resume from storage. */
static void reboot(void)
{
	zwave_radio_stop(radio_b);
	k_sleep(SETTLE);
	zassert_ok(zwave_app_init(radio_b, &info, &cb));
	zassert_ok(settings_load());
	zassert_ok(zwave_app_resume());
}

/** HomeID, NodeID, return routes and Lifeline survive a reboot; a reset forgets them. */
ZTEST(zwave_app, test_storage)
{
	const struct zwave_nwk_route *r;
	struct stored s;

	CTL_SEND(0x85, 0x01, 0x01, CTL);
	/* Assign Return Route to the controller through the other node (5006 4.3.2.12.3). */
	CTL_SEND(0x01, 0x0C, CTL, 0x01, OTHER, 0, 0, 0, 0x10);
	s = flash_contents();
	zassert_equal(sys_get_le32(s.id), HOME_ID);
	zassert_equal(s.id[4], DUT);
	zassert_equal(s.lifeline_len, 3, "one destination");

	reboot();
	zassert_equal(zwave_nwk_home_id(zwave_app_nwk()), HOME_ID);
	zassert_equal(zwave_nwk_node_id(zwave_app_nwk()), DUT);
	r = zwave_nwk_return_route(zwave_app_nwk(), CTL, 0);
	zassert_not_null(r);
	zassert_equal(r->hops, 1);
	zassert_equal(r->repeaters[0], OTHER);
	CTL_SEND(0x85, 0x02, 0x01);
	EXPECT(&ctl, 0x85, 0x03, 0x01, CONFIG_ZWAVE_APP_LIFELINE_NODES, 0x00, CTL);

	zassert_ok(zwave_app_reset_locally());
	s = flash_contents();
	zassert_equal(s.id[4], 0);
	zassert_equal(s.lifeline_len, 0);
	reboot();
	zassert_equal(zwave_nwk_node_id(zwave_app_nwk()), 0);
	zassert_is_null(zwave_nwk_return_route(zwave_app_nwk(), CTL, 0));
	zassert_ok(zwave_app_start(HOME_ID, DUT));
	CTL_SEND(0x85, 0x02, 0x01);
	EXPECT(&ctl, 0x85, 0x03, 0x01, CONFIG_ZWAVE_APP_LIFELINE_NODES, 0x00);
}

/** The controller's side of Security 2, scripted on the bare MAC. */
static struct {
	/** Keys by enum zwave_sec. */
	struct s2_keys keys[ZWAVE_SEC_TEMP + 1];
	/** The SPAN shared with the node under test. */
	struct s2_drbg span;
	/** Its Security Class, or ZWAVE_SEC_NONE for none. */
	uint8_t span_sec;
	/** Our REI, last given in a Nonce Report. */
	uint8_t rei[S2_EI_LEN];
	uint8_t seq;
} cs;

/** A network key for S2 Unauthenticated. */
static const uint8_t net_key[S2_KEY_LEN] = {0x10, 0x21, 0x32, 0x43, 0x54, 0x65, 0x76, 0x87,
					    0x98, 0xA9, 0xBA, 0xCB, 0xDC, 0xED, 0xFE, 0x0F};

static size_t cs_aad(uint8_t *aad, uint8_t src, uint8_t dst, const uint8_t *f, uint8_t len,
		     uint8_t hdr)
{
	aad[0] = src;
	aad[1] = dst;
	sys_put_be32(HOME_ID, &aad[2]);
	sys_put_be16(len, &aad[6]);
	aad[8] = f[2];
	aad[9] = f[3];
	memcpy(&aad[10], &f[4], hdr - 4);

	return 10 + hdr - 4;
}

/** Answer the node's Nonce Get with a fresh REI; our SPAN is then gone. */
static void cs_nonce_report(void)
{
	uint8_t rsp[4 + S2_EI_LEN] = {0x9F, 0x02, ++cs.seq, 0x01};

	for (size_t i = 0; i < S2_EI_LEN; i++) {
		cs.rei[i] = cs.seq + i;
	}
	memcpy(&rsp[4], cs.rei, S2_EI_LEN);
	cs.span_sec = ZWAVE_SEC_NONE;
	send_from(&ctl, DUT, rsp, sizeof(rsp));
}

/**
 * @brief Decrypt the node's Message Encapsulation in the controller's log.
 *
 * @param sec Security Class expected.
 * @param out Plaintext.
 * @return Plaintext length.
 */
static size_t cs_decrypt(uint8_t sec, uint8_t *out)
{
	const struct logged *l = find(&ctl, (const uint8_t[]){0x9F, 0x03}, 2);
	uint8_t aad[64], nonce[S2_KEY_LEN];
	uint8_t hdr = 4;
	size_t aad_len;

	zassert_not_null(l, "no S2 frame");
	for (bool more = l->data[3] & 0x01; more; hdr += l->data[hdr]) {
		more = l->data[hdr + 1] & 0x80;
		if ((l->data[hdr + 1] & 0x3F) == 0x01) {
			uint8_t mei[S2_SEED_LEN];

			zassert_equal(l->data[hdr], 18, "bad SPAN Extension");
			zassert_ok(s2_mei(&l->data[hdr + 2], cs.rei, mei));
			zassert_ok(s2_drbg_init(&cs.span, mei, cs.keys[sec].pers));
			cs.span_sec = sec;
		}
	}
	zassert_equal(cs.span_sec, sec, "no SPAN for this class");
	aad_len = cs_aad(aad, DUT, CTL, l->data, l->len, hdr);
	zassert_ok(s2_drbg_generate(&cs.span, nonce));
	zassert_ok(s2_ccm_decrypt(cs.keys[sec].ccm, nonce, aad, aad_len, &l->data[hdr],
				  l->len - hdr, out), "not authentic");

	return l->len - hdr - S2_TAG_LEN;
}

/** Assert the node's last S2 frame to the controller decrypts to these bytes. */
#define CS_EXPECT(sec, ...)                                                                    \
	do {                                                                                   \
		const uint8_t exp_[] = {__VA_ARGS__};                                          \
		uint8_t pt_[ZWAVE_RADIO_MAX_FRAME_SIZE];                                       \
		zassert_equal(cs_decrypt(sec, pt_), sizeof(exp_));                             \
		zassert_mem_equal(pt_, exp_, sizeof(exp_));                                    \
	} while (0)

/**
 * @brief Send from the controller, S2 encapsulated; get a nonce first if needed.
 *
 * @param sec Security Class.
 * @param uext Unencrypted extensions, or NULL.
 * @param ulen Their length.
 * @param eext Encrypted extensions, or NULL.
 * @param elen Their length.
 * @param cmd The command.
 * @param len Its length.
 */
static void cs_send_ext(uint8_t sec, const uint8_t *uext, uint8_t ulen, const uint8_t *eext,
			uint8_t elen, const uint8_t *cmd, uint8_t len)
{
	uint8_t f[ZWAVE_RADIO_MAX_FRAME_SIZE] = {0x9F, 0x03};
	uint8_t aad[64], nonce[S2_KEY_LEN];
	uint8_t n = 4;

	if (cs.span_sec != sec) {
		const uint8_t get[] = {0x9F, 0x01, ++cs.seq};
		static const uint8_t sei[S2_EI_LEN] = {0x5E, 0x15};
		uint8_t mei[S2_SEED_LEN];
		const struct logged *l;

		send_from(&ctl, DUT, get, sizeof(get));
		l = find(&ctl, (const uint8_t[]){0x9F, 0x02}, 2);
		zassert_not_null(l, "no Nonce Report");
		zassert_equal(l->data[3], 0x01, "no SOS");
		zassert_ok(s2_mei(sei, &l->data[4], mei));
		zassert_ok(s2_drbg_init(&cs.span, mei, cs.keys[sec].pers));
		cs.span_sec = sec;
		f[3] = 0x01;
		f[n++] = 18;
		f[n++] = ulen ? 0xC1 : 0x41;
		memcpy(&f[n], sei, S2_EI_LEN);
		n += S2_EI_LEN;
	}
	if (ulen) {
		f[3] |= 0x01;
		memcpy(&f[n], uext, ulen);
		n += ulen;
	}
	f[2] = ++cs.seq;
	if (elen) {
		f[3] |= 0x02;
		memcpy(&f[n], eext, elen);
	}
	memcpy(&f[n + elen], cmd, len);
	len += elen;
	zassert_ok(s2_drbg_generate(&cs.span, nonce));
	zassert_ok(s2_ccm_encrypt(cs.keys[sec].ccm, nonce, aad,
				  cs_aad(aad, CTL, DUT, f, n + len + S2_TAG_LEN, n), &f[n], len));
	send_from(&ctl, DUT, f, n + len + S2_TAG_LEN);
}

static void cs_send(uint8_t sec, const uint8_t *cmd, uint8_t len)
{
	cs_send_ext(sec, NULL, 0, NULL, 0, cmd, len);
}

#define CS_SEND(sec, ...)                                                                      \
	do {                                                                                   \
		const uint8_t cmd_[] = {__VA_ARGS__};                                          \
		cs_send(sec, cmd_, sizeof(cmd_));                                              \
	} while (0)

/** Bootstrap the node with S2 Unauthenticated, as the including controller (5046 Figure 4.19). */
static void s2_bootstrap(void)
{
	uint8_t priv_a[S2_X25519_LEN], pub_a[S2_X25519_LEN], pub_b[S2_X25519_LEN];
	uint8_t shared[S2_X25519_LEN], dsk[ZWAVE_DSK_LEN];
	uint8_t pkr[3 + S2_X25519_LEN] = {0x9F, 0x08, 0x01};
	const struct logged *l;

	memset(&cs, 0, sizeof(cs));
	zassert_ok(s2_network_key_expand(net_key, &cs.keys[ZWAVE_SEC_S2_UNAUTH]));
	zwave_s2_included();

	CTL_SEND(0x9F, 0x04); /* KEX Get */
	EXPECT(&ctl, 0x9F, 0x05, 0x04, 0x02, 0x01, 0x03); /* NLS supported */
	CTL_SEND(0x9F, 0x06, 0x00, 0x02, 0x01, 0x01); /* KEX Set: S2 Unauthenticated */
	l = find(&ctl, (const uint8_t[]){0x9F, 0x08, 0x00}, 3);
	zassert_not_null(l, "no Public Key Report");
	zassert_equal(l->len, 3 + S2_X25519_LEN);
	memcpy(pub_b, &l->data[3], S2_X25519_LEN);
	zassert_ok(zwave_app_dsk(dsk));
	zassert_mem_equal(pub_b, dsk, ZWAVE_DSK_LEN, "public key is not the DSK");

	for (size_t i = 0; i < sizeof(priv_a); i++) {
		priv_a[i] = i + 1;
	}
	zassert_ok(s2_x25519_public(priv_a, pub_a));
	zassert_ok(s2_x25519_shared(priv_a, pub_b, shared));
	zassert_ok(s2_temp_keys(shared, pub_a, pub_b, &cs.keys[ZWAVE_SEC_TEMP]));
	memcpy(&pkr[3], pub_a, S2_X25519_LEN);
	send_from(&ctl, DUT, pkr, sizeof(pkr));

	/* The node needs a nonce for the temporary key, then echoes KEX Set. */
	zassert_not_null(find(&ctl, (const uint8_t[]){0x9F, 0x01}, 2), "no Nonce Get");
	cs_nonce_report();
	CS_EXPECT(ZWAVE_SEC_TEMP, 0x9F, 0x06, 0x01, 0x02, 0x01, 0x01);

	CS_SEND(ZWAVE_SEC_TEMP, 0x9F, 0x05, 0x05, 0x02, 0x01, 0x03); /* KEX Report (Echo) */
	CS_EXPECT(ZWAVE_SEC_TEMP, 0x9F, 0x09, 0x01); /* Network Key Get */
	{
		uint8_t nkr[3 + S2_KEY_LEN] = {0x9F, 0x0A, 0x01};

		memcpy(&nkr[3], net_key, S2_KEY_LEN);
		cs_send(ZWAVE_SEC_TEMP, nkr, sizeof(nkr));
	}
	/* Network Key Verify with the new key, after a nonce for it. */
	zassert_not_null(find(&ctl, (const uint8_t[]){0x9F, 0x01}, 2), "no Nonce Get");
	cs_nonce_report();
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x0B);

	CS_SEND(ZWAVE_SEC_TEMP, 0x9F, 0x0C, 0x02); /* Transfer End: key verified */
	CS_EXPECT(ZWAVE_SEC_TEMP, 0x9F, 0x0C, 0x01); /* Transfer End: key request complete */
	zassert_equal(zwave_s2_highest(), ZWAVE_SEC_S2_UNAUTH);
}

/** S2 bootstrapping, then commands only at the granted class (5046 clauses 4.2.6.6.4,
 * 4.2.6.1.3 and 4.2.6.8).
 */
ZTEST(zwave_app, test_s2_bootstrap)
{
	const struct logged *l;

	s2_bootstrap();

	/* The NIF keeps only the always non-secure command classes. */
	CTL_SEND(0x01, 0x02);
	l = find(&ctl, (const uint8_t[]){0x01, 0x01}, 2);
	zassert_not_null(l);
	zassert_not_null(memchr(&l->data[7], 0x9F, l->len - 7));
	zassert_is_null(memchr(&l->data[7], 0x25, l->len - 7), "Binary Switch still non-secure");

	/* Non-secure Binary Switch Set is ignored, the secure one works and is answered. */
	CTL_SEND(0x25, 0x01, 0xFF);
	zassert_equal(switch_cb_state, -1);
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x01, 0xFF);
	zassert_equal(switch_cb_state, 1);
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x02);
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x03, 0xFF, 0xFF, 0x00);

	/* Commands Supported Report lists the secure command classes only. */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x0D);
	{
		uint8_t pt[ZWAVE_RADIO_MAX_FRAME_SIZE];
		size_t n = cs_decrypt(ZWAVE_SEC_S2_UNAUTH, pt);

		zassert_true(n > 2);
		zassert_equal(pt[1], 0x0E);
		zassert_not_null(memchr(&pt[2], 0x25, n - 2));
		zassert_is_null(memchr(&pt[2], 0x9F, n - 2));
		zassert_is_null(memchr(&pt[2], 0x55, n - 2));
	}

	/* A frame that does not authenticate gets a Nonce Report with SOS. */
	cs.span_sec = ZWAVE_SEC_S2_UNAUTH;
	memset(&cs.span, 0, sizeof(cs.span));
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x01, 0x00);
	zassert_not_null(find(&ctl, (const uint8_t[]){0x9F, 0x02}, 2));
	zassert_equal(switch_cb_state, 1);

	/* The keys survive a reboot; a reset forgets them. */
	reboot();
	zassert_equal(zwave_s2_highest(), ZWAVE_SEC_S2_UNAUTH);
	zassert_ok(zwave_app_reset_locally());
	zassert_equal(zwave_s2_highest(), ZWAVE_SEC_NONE);
}

/** Bad KEX Sets are refused; an authenticated grant obfuscates the DSK (5046 4.2.6.6.5). */
ZTEST(zwave_app, test_s2_kex_checks)
{
	const struct logged *l;

	zwave_s2_included();
	CTL_SEND(0x9F, 0x04);
	CTL_SEND(0x9F, 0x06, 0x00, 0x02, 0x01, 0x04); /* S2 Access Control: not requested */
	EXPECT(&ctl, 0x9F, 0x07, 0x01);

	zwave_s2_included();
	CTL_SEND(0x9F, 0x04);
	CTL_SEND(0x9F, 0x06, 0x00, 0x03, 0x01, 0x01); /* two schemes */
	EXPECT(&ctl, 0x9F, 0x07, 0x02);

	zwave_s2_included();
	CTL_SEND(0x9F, 0x04);
	CTL_SEND(0x9F, 0x06, 0x00, 0x02, 0x01, 0x02); /* S2 Authenticated */
	l = find(&ctl, (const uint8_t[]){0x9F, 0x08, 0x00}, 3);
	zassert_not_null(l);
	zassert_equal(l->data[3], 0);
	zassert_equal(l->data[4], 0);
	CTL_SEND(0x9F, 0x07, 0x06); /* KEX Fail: cancel */
	zassert_equal(zwave_s2_highest(), ZWAVE_SEC_NONE);

	/* Outside bootstrapping KEX commands get no answer. */
	CTL_SEND(0x9F, 0x04);
	EXPECT_NONE(&ctl, 0x9F, 0x05);
}

/** The controller's inner MPAN state of its S2 Multicast group. */
static uint8_t mpan_state[S2_KEY_LEN];

/** Increment a 16-byte big-endian integer. */
static void mpan_next(uint8_t state[S2_KEY_LEN])
{
	for (int i = S2_KEY_LEN - 1; i >= 0 && ++state[i] == 0; i--) {
	}
}

/** Send an S2 Multicast frame from the controller to broadcast (5046 clause 4.2.6.5.3). */
static void cs_multicast(uint8_t group, const uint8_t *cmd, uint8_t len)
{
	uint8_t f[ZWAVE_RADIO_MAX_FRAME_SIZE] = {0x9F, 0x03, ++cs.seq, 0x01, 3, 0x43, group};
	uint8_t aad[64], nonce[S2_KEY_LEN];
	const uint8_t n = 7;

	memcpy(&f[n], cmd, len);
	zassert_ok(s2_aes(cs.keys[ZWAVE_SEC_S2_UNAUTH].mpan, mpan_state, nonce));
	mpan_next(mpan_state);
	zassert_ok(s2_ccm_encrypt(cs.keys[ZWAVE_SEC_S2_UNAUTH].ccm, nonce, aad,
				  cs_aad(aad, CTL, group, f, n + len + S2_TAG_LEN, n), &f[n], len));
	send_from(&ctl, ZWAVE_NODE_ID_BROADCAST, f, n + len + S2_TAG_LEN);
}

/** S2 Multicast: MPAN delivery, multicast frames, follow-ups and MOS (5046 4.2.6.5.3). */
ZTEST(zwave_app, test_s2_multicast)
{
	static const uint8_t on[] = {0x25, 0x01, 0xFF};
	static const uint8_t off[] = {0x25, 0x01, 0x00};
	const uint8_t mgrp[] = {3, 0x43, 7};
	uint8_t mpan_ext[19] = {19, 0x42, 7};

	s2_bootstrap();

	/* A group the node does not know: ignored. */
	cs_multicast(7, on, sizeof(on));
	zassert_equal(switch_cb_state, -1);

	/* The MPAN comes in a singlecast frame; then multicast works. */
	for (size_t i = 0; i < S2_KEY_LEN; i++) {
		mpan_state[i] = 0xA0 + i;
	}
	memcpy(&mpan_ext[3], mpan_state, S2_KEY_LEN);
	cs_send_ext(ZWAVE_SEC_S2_UNAUTH, NULL, 0, mpan_ext, sizeof(mpan_ext), NULL, 0);
	cs_multicast(7, on, sizeof(on));
	zassert_equal(switch_cb_state, 1);

	/* A singlecast follow-up advances the MPAN by one (5046 Table 4.10). */
	cs_send_ext(ZWAVE_SEC_S2_UNAUTH, mgrp, sizeof(mgrp), NULL, 0, on, sizeof(on));
	EXPECT_NONE(&ctl, 0x9F, 0x02);
	mpan_next(mpan_state);
	cs_multicast(7, off, sizeof(off));
	zassert_equal(switch_cb_state, 0);

	/* A lost multicast frame is skipped by trying ahead. */
	mpan_next(mpan_state);
	cs_multicast(7, on, sizeof(on));
	zassert_equal(switch_cb_state, 1);

	/* A follow-up for an unknown group gets one Nonce Report with MOS and no REI. */
	{
		const uint8_t other_grp[] = {3, 0x43, 9};

		const struct logged *l;

		cs_send_ext(ZWAVE_SEC_S2_UNAUTH, other_grp, sizeof(other_grp), NULL, 0, off,
			    sizeof(off));
		l = find(&ctl, (const uint8_t[]){0x9F, 0x02}, 2);
		zassert_not_null(l, "no Nonce Report");
		zassert_equal(l->len, 4, "REI sent");
		zassert_equal(l->data[3], 0x02, "not MOS only");
		cs_send_ext(ZWAVE_SEC_S2_UNAUTH, other_grp, sizeof(other_grp), NULL, 0, off,
			    sizeof(off));
		EXPECT_NONE(&ctl, 0x9F, 0x02);
	}
}

/** Supervised follow-up for an unknown group: the Supervision Report carries MOS. */
ZTEST(zwave_app, test_s2_multicast_supervised_mos)
{
	const uint8_t grp[] = {3, 0x43, 11};
	static const uint8_t sup[] = {0x6C, 0x01, 0x03, 0x03, 0x25, 0x01, 0xFF};
	const struct logged *l;
	uint8_t pt[ZWAVE_RADIO_MAX_FRAME_SIZE];

	s2_bootstrap();
	cs_send_ext(ZWAVE_SEC_S2_UNAUTH, grp, sizeof(grp), NULL, 0, sup, sizeof(sup));
	l = find(&ctl, (const uint8_t[]){0x9F, 0x03}, 2);
	zassert_not_null(l);
	zassert_equal(l->data[3] & 0x01, 0x01, "no extension");
	zassert_equal(l->data[4], 2, "not a MOS Extension");
	zassert_equal(l->data[5] & 0x3F, 0x04, "not a MOS Extension");
	zassert_equal(cs_decrypt(ZWAVE_SEC_S2_UNAUTH, pt), 5);
	zassert_equal(pt[0], 0x6C);
	zassert_equal(pt[3], 0xFF);
	EXPECT_NONE(&ctl, 0x9F, 0x02);
}

/** NWI or Auth HomeID from DSK bytes (5006 Figures 4.11 and 4.12). */
static uint32_t ss_home_id(const uint8_t *p)
{
	return (sys_get_be32(p) | 0xC0000000U) & ~1U;
}

/** Find a SmartStart command in an Inclusion Request Explore Frame the controller heard. */
static const struct logged *find_explore(uint8_t cmd)
{
	for (size_t i = 0; i < ctl.log_len; i++) {
		const struct logged *l = &ctl.log[i];

		/* Explore header: Version 1, Inclusion Request; HomeID 0; then the DLPDU. */
		if (l->src == 0 && l->len > 14 && l->data[0] == 0x21 &&
		    l->data[12] == 0x01 && l->data[13] == cmd) {
			/* TTL 4 and no repeater yet: the controller ignores other counts. */
			zassert_equal(l->data[3], 0x40, "TTL or Repeater Count");
			return l;
		}
	}

	return NULL;
}

/** Leave the network, then enter SmartStart; returns the Auth HomeID. */
static uint32_t smart_start_begin(void)
{
	uint8_t dsk[ZWAVE_DSK_LEN];
	const struct logged *l;

	zassert_ok(zwave_app_reset_locally());
	zassert_ok(zwave_app_dsk(dsk));
	zwave_mac_set_promiscuous(&ctl.mac, true);
	ctl.log_len = 0;
	zassert_ok(zwave_app_smart_start());
	k_sleep(SETTLE);
	l = find_explore(0x27);
	zassert_not_null(l, "no SmartStart Prime");
	zassert_equal(l->data[17], GENERIC_SWITCH, "not the NIF fields");
	k_sleep(K_SECONDS(4));
	zassert_not_null(find_explore(0x28), "no SmartStart Inclusion Request");
	zwave_mac_set_promiscuous(&ctl.mac, false);

	return ss_home_id(&dsk[12]);
}

/** Assign IDs on the Auth HomeID, then the neighbour discovery that ends inclusion. */
static void smart_start_include(uint32_t auth)
{
	uint8_t assign[] = {0x01, 0x03, DUT, 0, 0, 0, 0};
	const struct zwave_mac_tx tx = {
		.dst = 0,
		.seq = 1,
		.home_id = auth,
		.channel = EU_CH_R1_R2,
		.rate = ZWAVE_RADIO_RATE_R2,
		.payload = assign,
		.payload_len = sizeof(assign),
	};

	sys_put_be32(HOME_ID, &assign[3]);
	zassert_ok(zwave_mac_send(&ctl.mac, &tx));
	k_sleep(SETTLE);
	zassert_equal(zwave_nwk_node_id(zwave_app_nwk()), DUT);
	CTL_SEND(0x01, 0x05); /* Get Nodes In Range */
	EXPECT(&ctl, 0x01, 0x06, 29, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	       0, 0, 0, 0, 0, 0, 0, 0, 0, 0x00);
}

/** SmartStart inclusion with S2 bootstrapping (5006 clause 4.5.4.3.5). */
ZTEST(zwave_app, test_smart_start)
{
	smart_start_include(smart_start_begin());
	s2_bootstrap();
	zassert_equal(zwave_nwk_node_id(zwave_app_nwk()), DUT);
	zassert_equal(zwave_s2_highest(), ZWAVE_SEC_S2_UNAUTH);

	/* In a network, SmartStart sends one Included Node Information instead. */
	zwave_mac_set_promiscuous(&ctl.mac, true);
	ctl.log_len = 0;
	zassert_ok(zwave_app_smart_start());
	k_sleep(SETTLE);
	zwave_mac_set_promiscuous(&ctl.mac, false);
	zassert_not_null(find(&ctl, (const uint8_t[]){0x21}, 1), "no Explore Frame");
	zassert_is_null(find_explore(0x27), "Prime while included");
}

/** A failed S2 bootstrapping after SmartStart: leave and return to SmartStart (4.5.4.3.6). */
ZTEST(zwave_app, test_smart_start_failed)
{
	smart_start_include(smart_start_begin());
	CTL_SEND(0x9F, 0x04);
	zwave_mac_set_promiscuous(&ctl.mac, true);
	CTL_SEND(0x9F, 0x06, 0x00, 0x02, 0x01, 0x04); /* not requested: KEX Fail */
	k_sleep(SETTLE);
	zwave_mac_set_promiscuous(&ctl.mac, false);
	zassert_equal(zwave_nwk_node_id(zwave_app_nwk()), 0, "still included");
	zassert_not_null(find_explore(0x27), "not back in SmartStart");
	zwave_nwk_smart_start_stop(zwave_app_nwk());
}

/** A bootstrapping command at the wrong Security Class gets KEX Fail AUTH (5046 4.2.6.6.5). */
ZTEST(zwave_app, test_s2_kex_wrong_class)
{
	zwave_s2_included();
	CTL_SEND(0x9F, 0x04);
	CTL_SEND(0x9F, 0x06, 0x00, 0x02, 0x01, 0x01);
	/* Network Key Report sent non-securely instead of with the temporary key. */
	CTL_SEND(0x9F, 0x0A, 0x01, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16);
	EXPECT(&ctl, 0x9F, 0x07, 0x07);
	zassert_equal(zwave_s2_highest(), ZWAVE_SEC_NONE);
}

/** Network Layer Security: state, then network commands only S2 encrypted (5046 4.2.7). */
ZTEST(zwave_app, test_s2_nls)
{
	const struct zwave_nwk_route *r;

	s2_bootstrap();
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x11); /* NLS State Get */
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x12, 0x01);

	/* Before NLS, an Assign Return Route works non-securely. */
	CTL_SEND(0x01, 0x0C, CTL, 0x01, OTHER, 0, 0, 0, 0x10);
	zassert_not_null(zwave_nwk_return_route(zwave_app_nwk(), CTL, 0));

	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x13, 0x01); /* NLS State Set: enable */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x11);
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x12, 0x03);

	/* Now non-securely it is ignored, S2 encrypted it works. */
	CTL_SEND(0x01, 0x0C, OTHER, 0x01, CTL, 0, 0, 0, 0x10);
	zassert_is_null(zwave_nwk_return_route(zwave_app_nwk(), OTHER, 0));
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x01, 0x0C, OTHER, 0x01, CTL, 0, 0, 0, 0x10);
	r = zwave_nwk_return_route(zwave_app_nwk(), OTHER, 0);
	zassert_not_null(r);
	zassert_equal(r->repeaters[0], CTL);

	/* Answers to encrypted network commands are encrypted. */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x01, 0x05); /* Get Nodes In Range */
	{
		uint8_t pt[ZWAVE_RADIO_MAX_FRAME_SIZE];

		zassert_equal(cs_decrypt(ZWAVE_SEC_S2_UNAUTH, pt), 3 + 29 + 1);
		zassert_equal(pt[0], 0x01);
		zassert_equal(pt[1], 0x06);
	}
	CTL_SEND(0x01, 0x05);
	EXPECT_NONE(&ctl, 0x01, 0x06);

	/* Node Information stays non-secure. */
	CTL_SEND(0x01, 0x02);
	zassert_not_null(find(&ctl, (const uint8_t[]){0x01, 0x01}, 2));

	/* NLS stays enabled across a reboot and cannot be disabled. */
	reboot();
	CTL_SEND(0x01, 0x05);
	EXPECT_NONE(&ctl, 0x01, 0x06);
}

/** Firmware Update Meta Data. */
#define FW_CC         0x7A
/** Data bytes per Update Report in the tests: a report fits one frame. */
#define FW_FRAGMENT   40
/** Bytes of firmware in the test image. */
#define FW_BODY       130
/** The repeat interval of Update Get, and a bit. */
#define FW_RETRY      K_MSEC(10100)
/** The time after which a transfer is given up, and a retry interval. */
#define FW_GIVE_UP    K_SECONDS(131)
/** The time to the reboot, and a bit. */
#define FW_REBOOT     K_MSEC(1200)
/** WaitTime of a successful Status Report. */
#define FW_WAIT       CONFIG_ZWAVE_APP_FIRMWARE_UPDATE_WAIT_TIME
/** The upload slot. */
#define FW_SLOT       PARTITION_ID(slot1_partition)
/** The running slot. */
#define FW_RUN_SLOT   PARTITION_ID(slot0_partition)
/** MCUboot writes its magic at the end of a slot. */
#define FW_MAGIC_LEN  16

/** An MCUboot image: header, firmware, protected TLVs, and the start of the others. */
static struct fw_image {
	struct image_header hdr;
	uint8_t body[FW_BODY];
	struct image_tlv_info prot;
	/** One the node has to skip. */
	struct image_tlv other;
	uint8_t other_data[3];
	struct image_tlv id;
	uint8_t id_data[ZWAVE_FW_TLV_LEN];
	struct image_tlv_info tlvs;
} __packed fw_img;

/** Reports that carry @ref fw_img. */
#define FW_REPORTS DIV_ROUND_UP(sizeof(fw_img), FW_FRAGMENT)

/** Reboots the node under test asked for. */
static int reboots;
static K_THREAD_STACK_DEFINE(workq_stack, 4096);

/** Instead of rebooting, end the work queue's thread. */
FUNC_NORETURN void __wrap_sys_reboot(int type)
{
	ARG_UNUSED(type);

	reboots++;
	k_thread_abort(k_current_get());
	CODE_UNREACHABLE;
}

/** Wait for the reboot, and start the work queue again. */
static void expect_reboot(void)
{
	reboots = 0;
	k_sleep(FW_REBOOT);
	zassert_equal(reboots, 1, "no reboot");
	memset(&zwave_app_workq, 0, sizeof(zwave_app_workq));
	k_work_queue_start(&zwave_app_workq, workq_stack, K_THREAD_STACK_SIZEOF(workq_stack),
			   CONFIG_ZWAVE_APP_THREAD_PRIORITY, NULL);
}

/** Make a good image, and nothing in the upload slot. */
static void fw_img_init(void)
{
	const struct flash_area *fa;

	memset(&fw_img, 0, sizeof(fw_img));
	fw_img.hdr.ih_magic = IMAGE_MAGIC;
	fw_img.hdr.ih_hdr_size = sizeof(fw_img.hdr);
	fw_img.hdr.ih_img_size = FW_BODY;
	fw_img.hdr.ih_protect_tlv_size =
		offsetof(struct fw_image, tlvs) - offsetof(struct fw_image, prot);
	for (size_t i = 0; i < FW_BODY; i++) {
		fw_img.body[i] = i * 7;
	}
	fw_img.prot.it_magic = IMAGE_TLV_PROT_INFO_MAGIC;
	fw_img.prot.it_tlv_tot = fw_img.hdr.ih_protect_tlv_size;
	fw_img.other.it_type = IMAGE_TLV_SEC_CNT;
	fw_img.other.it_len = sizeof(fw_img.other_data);
	fw_img.id.it_type = ZWAVE_FW_TLV_ID;
	fw_img.id.it_len = sizeof(fw_img.id_data);
	sys_put_be16(info.manufacturer_id, &fw_img.id_data[0]);
	sys_put_be16(info.firmware_id, &fw_img.id_data[2]);
	fw_img.tlvs.it_magic = IMAGE_TLV_INFO_MAGIC;

	zassert_ok(flash_area_open(FW_SLOT, &fa));
	zassert_ok(flash_area_erase(fa, 0, fa->fa_size));
	flash_area_close(fa);
}

/** Request Get of version @p len for @ref fw_img; expect this status. */
static void fw_request(uint8_t len, bool delayed, uint8_t status)
{
	uint16_t crc = crc16_itu_t(TS_FCS_INIT, (const uint8_t *)&fw_img, sizeof(fw_img));
	const uint8_t cmd[] = {FW_CC, 0x03, 0x12, 0x34, 0x56, 0x78, crc >> 8, crc & 0xFF,
			       0, 0, FW_FRAGMENT, delayed, 3};

	send_from(&ctl, DUT, cmd, len);
	EXPECT(&ctl, FW_CC, 0x04, status, 0x00);
}

/** Send report @p n of @ref fw_img, its checksum changed by @p crc_error. */
static void fw_report(uint16_t n, uint16_t crc_error)
{
	uint8_t f[4 + FW_FRAGMENT + 2] = {FW_CC, 0x06};
	size_t off = (n - 1) * FW_FRAGMENT;
	uint8_t len = MIN(FW_FRAGMENT, sizeof(fw_img) - off);
	bool last = off + len == sizeof(fw_img);

	sys_put_be16(n | (last ? BIT(15) : 0), &f[2]);
	memcpy(&f[4], (const uint8_t *)&fw_img + off, len);
	sys_put_be16(crc16_itu_t(TS_FCS_INIT, f, 4 + len) ^ crc_error, &f[4 + len]);
	send_from(&ctl, DUT, f, 4 + len + 2);
}

/** Answer every Update Get; expect this status at the end. */
static void fw_transfer(uint8_t status)
{
	uint8_t wait = status == 0xFF ? FW_WAIT : 0;

	for (uint16_t n = 1; n <= FW_REPORTS; n++) {
		EXPECT(&ctl, FW_CC, 0x05, 0x01, 0x00, n);
		fw_report(n, 0);
	}
	EXPECT(&ctl, FW_CC, 0x07, status, 0x00, wait);
}

/** The upload slot holds @ref fw_img. */
static void fw_check_stored(void)
{
	static uint8_t buf[sizeof(fw_img)];
	const struct flash_area *fa;

	zassert_ok(flash_area_open(FW_SLOT, &fa));
	zassert_ok(flash_area_read(fa, boot_get_image_start_offset(FW_SLOT), buf, sizeof(buf)));
	zassert_mem_equal(buf, &fw_img, sizeof(buf));
	flash_area_close(fa);
}

/** Meta data (5046 clause 3.2.22), and nothing by broadcast. */
ZTEST(zwave_app, test_fw_meta_data)
{
	static const uint8_t get[] = {FW_CC, 0x01};

	CTL_SEND(FW_CC, 0x01);
	EXPECT(&ctl, FW_CC, 0x02, 0x12, 0x34, 0x56, 0x78, 0, 0, 0xFF, 0, 0, 81, 3, 0x03);
	send_from(&ctl, ZWAVE_NODE_ID_BROADCAST, get, sizeof(get));
	EXPECT_NONE(&ctl, FW_CC);
	CTL_SEND(FW_CC, 0x0A, 0x12, 0x34, 0x56, 0x78, 0, 0, FW_FRAGMENT, 3);
	EXPECT(&ctl, FW_CC, 0x0B, 0x03, 0x00, 0x00);
}

/** A good image is stored and boots next; a corrupted and a lost report are requested again. */
ZTEST(zwave_app, test_fw_update)
{
	fw_img_init();
	fw_request(13, false, 0xFF);
	EXPECT(&ctl, FW_CC, 0x05, 0x01, 0x00, 0x01);
	fw_report(1, 1);
	EXPECT_NONE(&ctl, FW_CC);
	fw_report(2, 0);
	EXPECT_NONE(&ctl, FW_CC);
	ctl.log_len = 0;
	k_sleep(FW_RETRY);
	fw_transfer(0xFF);
	fw_check_stored();
	zassert_equal(mcuboot_swap_type(), BOOT_SWAP_TYPE_TEST);
	expect_reboot();
}

/** Version 1 controllers send neither target nor fragment size, and know two error codes. */
ZTEST(zwave_app, test_fw_update_v1)
{
	fw_img_init();
	fw_img.hdr.ih_magic = 0;
	fw_request(8, false, 0xFF);
	fw_transfer(0x01);
	fw_img_init();
	fw_request(8, false, 0xFF);
	fw_transfer(0xFF);
	expect_reboot();
}

/** Delayed activation: only the right Activation Set boots the image. */
ZTEST(zwave_app, test_fw_activation)
{
	uint16_t crc;

	fw_img_init();
	crc = crc16_itu_t(TS_FCS_INIT, (const uint8_t *)&fw_img, sizeof(fw_img));
	fw_request(13, true, 0xFF);
	fw_transfer(0xFD);
	zassert_equal(mcuboot_swap_type(), BOOT_SWAP_TYPE_NONE);

	CTL_SEND(FW_CC, 0x08, 0x12, 0x34, 0x56, 0x78, crc >> 8, (crc & 0xFF) ^ 1, 0, 3);
	EXPECT(&ctl, FW_CC, 0x09, 0x12, 0x34, 0x56, 0x78, crc >> 8, (crc & 0xFF) ^ 1, 0, 0x00, 3);
	zassert_equal(mcuboot_swap_type(), BOOT_SWAP_TYPE_NONE);
	CTL_SEND(FW_CC, 0x08, 0x12, 0x34, 0x56, 0x78, crc >> 8, crc & 0xFF, 0, 3);
	EXPECT(&ctl, FW_CC, 0x09, 0x12, 0x34, 0x56, 0x78, crc >> 8, crc & 0xFF, 0, 0xFF, 3);
	zassert_equal(mcuboot_swap_type(), BOOT_SWAP_TYPE_TEST);
	expect_reboot();
}

/** Requests the node must reject. */
ZTEST(zwave_app, test_fw_request_rejected)
{
	static const uint8_t busy[] = {FW_CC, 0x03, 0x12, 0x34, 0x56, 0x78, 0, 0,
				       0, 0, FW_FRAGMENT, 0, 3};
	static const uint8_t erased[FW_MAGIC_LEN] = {[0 ... FW_MAGIC_LEN - 1] = 0xFF};
	uint8_t magic[FW_MAGIC_LEN];
	const struct flash_area *fa;

	fw_img_init();
	CTL_SEND(FW_CC, 0x03, 0x12, 0x35, 0x56, 0x78, 0, 0, 0, 0, FW_FRAGMENT, 0, 3);
	EXPECT(&ctl, FW_CC, 0x04, 0x00, 0x00);
	CTL_SEND(FW_CC, 0x03, 0x12, 0x34, 0x56, 0x79, 0, 0, 0, 0, FW_FRAGMENT, 0, 3);
	EXPECT(&ctl, FW_CC, 0x04, 0x00, 0x00);
	CTL_SEND(FW_CC, 0x03, 0x12, 0x34, 0x56, 0x78, 0, 0, 1, 0, FW_FRAGMENT, 0, 3);
	EXPECT(&ctl, FW_CC, 0x04, 0x03, 0x00);
	CTL_SEND(FW_CC, 0x03, 0x12, 0x34, 0x56, 0x78, 0, 0, 0, 0, 82, 0, 3);
	EXPECT(&ctl, FW_CC, 0x04, 0x02, 0x00);
	CTL_SEND(FW_CC, 0x03, 0x12, 0x34, 0x56, 0x78, 0, 0, 0, 0, FW_FRAGMENT, 0, 4);
	EXPECT(&ctl, FW_CC, 0x04, 0x04, 0x00);
	EXPECT_NONE(&ctl, FW_CC, 0x05);

	/* Another node may not disturb a transfer. */
	fw_request(13, false, 0xFF);
	send_from(&other, DUT, busy, sizeof(busy));
	EXPECT(&other, FW_CC, 0x04, 0x05, 0x00);
	fw_transfer(0xFF);
	expect_reboot();

	/* While the running image is unconfirmed, the upload slot holds the one to revert to. */
	zassert_ok(flash_area_open(FW_SLOT, &fa));
	zassert_ok(flash_area_read(fa, fa->fa_size - FW_MAGIC_LEN, magic, FW_MAGIC_LEN));
	zassert_true(memcmp(magic, erased, FW_MAGIC_LEN) != 0);
	flash_area_close(fa);
	zassert_ok(flash_area_open(FW_RUN_SLOT, &fa));
	zassert_ok(flash_area_write(fa, fa->fa_size - FW_MAGIC_LEN, magic, FW_MAGIC_LEN));
	fw_request(13, false, 0x03);
	zassert_ok(boot_write_img_confirmed());
	fw_request(13, false, 0xFF);
	zassert_ok(flash_area_erase(fa, 0, fa->fa_size));
	flash_area_close(fa);
}

/** Images the node must not boot. */
ZTEST(zwave_app, test_fw_bad_image)
{
	/* The controller aborts by corrupting the last report's data. */
	fw_img_init();
	fw_request(13, false, 0xFF);
	fw_img.tlvs.it_magic = 0;
	fw_transfer(0x00);

	fw_img_init();
	fw_img.hdr.ih_magic = 0;
	fw_request(13, false, 0xFF);
	fw_transfer(0x06);

	fw_img_init();
	fw_img.hdr.ih_img_size = UINT32_MAX;
	fw_request(13, false, 0xFF);
	fw_transfer(0x05);

	fw_img_init();
	fw_img.other.it_len = UINT16_MAX;
	fw_request(13, false, 0xFF);
	fw_transfer(0x05);

	fw_img_init();
	fw_img.id_data[1] ^= 1;
	fw_request(13, false, 0xFF);
	fw_transfer(0x02);

	fw_img_init();
	fw_img.id_data[3] ^= 1;
	fw_request(13, false, 0xFF);
	fw_transfer(0x03);

	reboots = 0;
	k_sleep(FW_REBOOT);
	zassert_equal(reboots, 0);
	zassert_equal(mcuboot_swap_type(), BOOT_SWAP_TYPE_NONE);
}

/** A transfer that stops is given up, and leaving the network ends one. */
ZTEST(zwave_app, test_fw_timeout)
{
	fw_img_init();
	fw_request(13, false, 0xFF);
	fw_report(1, 0);
	EXPECT(&ctl, FW_CC, 0x05, 0x01, 0x00, 0x02);
	ctl.log_len = 0;
	k_sleep(FW_GIVE_UP);
	EXPECT(&ctl, FW_CC, 0x07, 0x01, 0x00, 0x00);

	fw_request(13, false, 0xFF);
	zassert_ok(zwave_app_reset_locally());
	ctl.log_len = 0;
	k_sleep(FW_RETRY);
	EXPECT_NONE(&ctl, FW_CC);
}
