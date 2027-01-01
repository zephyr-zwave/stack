/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Tests of Transport Service.
 */

#include <string.h>
#include <bootutil/image.h>
#include <zephyr/dfu/mcuboot.h>
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/storage/flash_map.h>
#include "zwave_test.h"
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/zwave/app.h>
#include "harness.h"
#include "zwave_radio_remote.h"

#include "app_common.h"

/** Segment payload the tests send. */
#define TS_SEG 39

/** Time for a segment to arrive and be answered. */
#define TS_SETTLE K_MSEC(50)

/** A little longer than aSarTransferTimeoutR2. */
#define TS_RX_WAIT K_MSEC(900)

/** A little longer than aSarSegmentCompleteTimeoutR2. */
#define TS_TX_WAIT K_MSEC(1100)

/** Within the transmission of the first of three segments. */
#define TS_TIE K_MSEC(5)

/** How often a tie is tried. */
#define TS_TIE_TRIES 4

/** After this the node has given up a datagram, and an Explore Frame with it. */
#define TS_GIVE_UP K_SECONDS(6)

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

/** Send the segment of @ref datagram at @p off from a scripted node, without clearing its log; with
 * @p ext, a header extension and the reserved bits set.
 */
static int try_segment_to(struct peer *p, uint8_t dst, uint8_t sid, uint16_t off, bool bad_fcs,
			  bool ext)
{
	static const uint8_t extension[] = {0x02, 0xAA, 0xBB};
	uint8_t f[TS_SEG + 7 + sizeof(extension)];
	uint8_t plen = MIN(TS_SEG, sizeof(datagram) - off);
	uint8_t n = 0;

	f[n++] = 0x55;
	f[n++] = off == 0 ? 0xC0 : 0xE0;
	f[n++] = sizeof(datagram);
	f[n++] = (sid << 4) | (ext ? 0x08 : 0) | (ext && off == 0 ? 0x07 : 0);
	if (off != 0) {
		f[n++] = off;
	}
	if (ext) {
		memcpy(&f[n], extension, sizeof(extension));
		n += sizeof(extension);
	}
	memcpy(&f[n], &datagram[off], plen);
	n += plen;
	sys_put_be16(crc16_itu_t(TS_FCS_INIT, f, n) ^ (bad_fcs ? 1 : 0), &f[n]);
	n += 2;

	const struct zwave_mac_tx tx = {
		.dst = dst,
		.seq = (p->seq++ % 0xF) + 1,
		.ack_req = dst != ZWAVE_NODE_ID_BROADCAST,
		.channel = EU_CH_R1_R2,
		.rate = ZWAVE_RADIO_RATE_R2,
		.payload = f,
		.payload_len = n,
	};

	int ret = zwave_mac_send(&p->mac, &tx);

	k_sleep(TS_SETTLE);

	return ret;
}

/** The same, which must arrive. */
static void send_segment_to(struct peer *p, uint8_t dst, uint8_t sid, uint16_t off, bool bad_fcs,
			    bool ext)
{
	TEST_ASSERT(try_segment_to(p, dst, sid, off, bad_fcs, ext) == 0,
		    "try_segment_to(p, dst, sid, off, bad_fcs, ext) is not 0");
}

/** The same to the node under test, without extension. */
static void send_segment_from(struct peer *p, uint8_t sid, uint16_t off, bool bad_fcs)
{
	send_segment_to(p, DUT, sid, off, bad_fcs, false);
}

/** The same from the controller. */
static void send_segment(uint8_t sid, uint16_t off, bool bad_fcs)
{
	send_segment_from(&ctl, sid, off, bad_fcs);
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
static void test_transport_service_fcs(void)
{
	TEST_START("transport_service_fcs");
	before();

	static const uint8_t frame[] = {0xC2, 0xA2, 0x15, 0x0D, 0x03, 0x03, 0x02, 0x0B, 0x01};

	TEST_ASSERT(crc16_itu_t(TS_FCS_INIT, frame, sizeof(frame)) == 0x2C66,
		    "crc16_itu_t(TS_FCS_INIT, frame, sizeof(frame)) is not 0x2C66");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_fcs");
}

/** All segments arrive (5046 clause 4.2.11.2.1); a repeat of the last is completed again. */
static void test_transport_service_receive(void)
{
	TEST_START("transport_service_receive");
	before();

	datagram_init();
	ctl.log_len = 0;
	send_segment(3, 0, false);
	send_segment(3, 39, false);
	TEST_ASSERT(count(&ctl, (const uint8_t[]){0x55}, 1) == 0, "answered early");
	send_segment(3, 78, false);
	EXPECT(&ctl, 0x55, 0xE8, 0x30);
	EXPECT(&ctl, 0x6C, 0x02, 0x05, 0xFF, 0x00);
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));

	/* Segment Complete lost (5046 clause 4.2.11.2.5): no second delivery. */
	ctl.log_len = 0;
	send_segment(3, 78, false);
	EXPECT(&ctl, 0x55, 0xE8, 0x30);
	TEST_ASSERT(count(&ctl, (const uint8_t[]){0x6C, 0x02}, 2) == 0,
		    "count(&ctl, (const uint8_t[]){0x6C, 0x02}, 2) is not 0");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_receive");
}

/** Header extensions and reserved bits are ignored (G.9959 clauses 10.1.3.1.3 and 10.1.3.1.4). */
static void test_transport_service_extension(void)
{
	TEST_START("transport_service_extension");
	before();

	datagram_init();
	ctl.log_len = 0;
	for (uint16_t off = 0; off < sizeof(datagram); off += TS_SEG) {
		send_segment_to(&ctl, DUT, 9, off, false, true);
	}
	EXPECT(&ctl, 0x55, 0xE8, 0x90);
	EXPECT(&ctl, 0x6C, 0x02, 0x05, 0xFF, 0x00);
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_extension");
}

/** A broadcast datagram is taken, but never answered, also if a segment is missing (G.9959
 * clauses 10.1.3.3 to 10.1.3.6.2).
 */
static void test_transport_service_broadcast(void)
{
	TEST_START("transport_service_broadcast");
	before();

	datagram_init();
	ctl.log_len = 0;
	for (uint16_t off = 0; off < sizeof(datagram); off += TS_SEG) {
		send_segment_to(&ctl, ZWAVE_NODE_ID_BROADCAST, 10, off, false, false);
	}
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));
	TEST_ASSERT(count(&ctl, (const uint8_t[]){0x55}, 1) == 0,
		    "count(&ctl, (const uint8_t[]){0x55}, 1) is not 0");

	send_segment_to(&ctl, ZWAVE_NODE_ID_BROADCAST, 11, 0, false, false);
	send_segment_to(&ctl, ZWAVE_NODE_ID_BROADCAST, 11, 2 * TS_SEG, false, false);
	k_sleep(TS_RX_WAIT);
	TEST_ASSERT(count(&ctl, (const uint8_t[]){0x55}, 1) == 0,
		    "count(&ctl, (const uint8_t[]){0x55}, 1) is not 0");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_broadcast");
}

/** A lost or corrupted middle segment is requested (5046 clause 4.2.11.2.3). */
static void test_transport_service_lost_segment(void)
{
	TEST_START("transport_service_lost_segment");
	before();

	datagram_init();
	ctl.log_len = 0;
	send_segment(4, 0, false);
	send_segment(4, 39, true);
	send_segment(4, 78, false);
	EXPECT(&ctl, 0x55, 0xC8, 0x40, 39);
	TEST_ASSERT(switch_cb_state == -1, "switch_cb_state is %lld, not -1",
		    (long long)(switch_cb_state));
	ctl.log_len = 0;
	send_segment(4, 39, false);
	EXPECT(&ctl, 0x55, 0xE8, 0x40);
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_lost_segment");
}

/** Without the First Segment there is no session: Segment Wait (5046 clause 4.2.11.2.2). */
static void test_transport_service_lost_first(void)
{
	TEST_START("transport_service_lost_first");
	before();

	datagram_init();
	ctl.log_len = 0;
	send_segment(5, 0, true);
	send_segment(5, 39, false);
	EXPECT(&ctl, 0x55, 0xF0, 0x00);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_lost_first");
}

/** A lost last segment is requested after the timeout, then the datagram is dropped (5046
 * clause 4.2.11.2.4).
 */
static void test_transport_service_lost_last(void)
{
	TEST_START("transport_service_lost_last");
	before();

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
	TEST_ASSERT(switch_cb_state == -1, "switch_cb_state is %lld, not -1",
		    (long long)(switch_cb_state));

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_lost_last");
}

/** A segment from another node during a transfer gets Segment Wait with the pending count. */
static void test_transport_service_busy(void)
{
	TEST_START("transport_service_busy");
	before();

	static const uint8_t first[] = {0x55, 0xC0, 0x40, 0x10, 0xAA};
	uint8_t f[sizeof(first) + 2];

	datagram_init();
	ctl.log_len = 0;
	send_segment(7, 0, false);
	memcpy(f, first, sizeof(first));
	sys_put_be16(crc16_itu_t(TS_FCS_INIT, f, sizeof(first)), &f[sizeof(first)]);
	send_from(&other, DUT, f, sizeof(f));
	EXPECT(&other, 0x55, 0xF0, 0x02);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_busy");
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
		TEST_ASSERT(sys_get_be16(&l->data[l->len - 2]) ==
				    crc16_itu_t(TS_FCS_INIT, l->data, l->len - 2),
			    "bad FCS");
		TEST_ASSERT(l->data[2] == len, "l->data[2] is %lld, not len",
			    (long long)(l->data[2]));
		TEST_ASSERT(l->len - hdr - 2 <= TS_SEG, "l->len - hdr - 2 is %lld, above TS_SEG",
			    (long long)(l->len - hdr - 2));
		memcpy(&got[off], &l->data[hdr], l->len - hdr - 2);
		*sid = l->data[3] >> 4;
		segments++;
	}
	TEST_ASSERT(segments == 3, "segments is %lld, not 3", (long long)(segments));
	TEST_ASSERT(memcmp(got, data, len) == 0, "got differs from data");
}

/** A long command is segmented; requests are answered and the last segment is sent again
 * once without Segment Complete (5046 clauses 4.2.11.2.3 to 4.2.11.2.5).
 */
static void test_transport_service_send(void)
{
	int err;
	TEST_START("transport_service_send");
	before();

	uint8_t sid = 0;

	datagram_init();
	ctl.log_len = 0;
	err = zwave_cc_send(CTL, ZWAVE_SEC_NONE, datagram, sizeof(datagram));
	TEST_ASSERT(err == 0, "zwave_cc_send failed (err %d)", err);
	k_sleep(SETTLE);
	check_sent(datagram, sizeof(datagram), &sid);
	err = zwave_cc_send(CTL, ZWAVE_SEC_NONE, datagram, sizeof(datagram));
	TEST_ASSERT(err == -EBUSY, "zwave_cc_send returned %d, not -EBUSY", err);

	CTL_SEND(0x55, 0xC8, sid << 4, 39);
	TEST_ASSERT(count(&ctl, (const uint8_t[]){0x55, 0xE0, sizeof(datagram), sid << 4, 39}, 5) ==
			    1,
		    "count(...) is not 1");
	CTL_SEND(0x55, 0xE8, sid << 4);
	err = zwave_cc_send(CTL, ZWAVE_SEC_NONE, datagram, sizeof(datagram));
	TEST_ASSERT(err == 0, "zwave_cc_send failed (err %d)", err);
	k_sleep(SETTLE);
	check_sent(datagram, sizeof(datagram), &sid);

	ctl.log_len = 0;
	k_sleep(TS_TX_WAIT);
	TEST_ASSERT(count(&ctl, (const uint8_t[]){0x55, 0xE0, sizeof(datagram), sid << 4, 78}, 5) ==
			    1,
		    "count(...) is not 1");
	k_sleep(TS_TX_WAIT);
	TEST_ASSERT(zwave_cc_send(CTL, ZWAVE_SEC_NONE, datagram, 10) == 0,
		    "short ones unsegmented");
	TEST_ASSERT(zwave_cc_send(CTL, ZWAVE_SEC_NONE, datagram, sizeof(datagram)) == 0,
		    "did not give up after one retry");
	k_sleep(SETTLE);
	CTL_SEND(0x55, 0xE8, (sid + 1) << 4);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_send");
}

/** Segments of @ref datagram that a scripted node got. */
static size_t segments_got(struct peer *p)
{
	uint32_t got = 0;

	for (size_t i = 0; i < p->log_len; i++) {
		const uint8_t *d = p->log[i].data;

		if (p->log[i].len > 4 && d[0] == 0x55 && d[2] == sizeof(datagram)) {
			if (d[1] == 0xC0) {
				got |= BIT(0);
			} else if (d[1] == 0xE0) {
				got |= BIT(d[4] / TS_SEG);
			}
		}
	}

	return POPCOUNT(got);
}

/** Two nodes send to each other: the lower NodeID gives way, and sends its datagram after the
 * other (G.9959 clause 10.1.3.6.4).
 */
static void test_transport_service_tie(void)
{
	int err;
	TEST_START("transport_service_tie");
	before();

	struct peer *const peers[] = {&other, &ctl};
	static const uint8_t nodes[] = {OTHER, CTL};

	datagram_init();
	ARRAY_FOR_EACH(peers, i) {
		struct peer *p = peers[i];
		bool yields = nodes[i] > DUT;
		const struct logged *first;
		bool tied = false;
		size_t before = 0;

		/*
		 * Both send at once. A frame that collides each time spoils the round: the
		 * node then sends an Explore Frame, which a scripted node does not answer.
		 */
		for (int tries = 0; tries < TS_TIE_TRIES && !tied; tries++) {
			int ret;

			if (tries != 0) {
				k_sleep(TS_GIVE_UP);
			}
			p->log_len = 0;
			err = zwave_cc_send(nodes[i], ZWAVE_SEC_NONE, datagram, sizeof(datagram));
			TEST_ASSERT(err == 0, "zwave_cc_send failed (err %d)", err);
			k_sleep(TS_TIE);
			ret = try_segment_to(p, DUT, 8, 0, false, false);
			before = segments_got(p);
			ret |= try_segment_to(p, DUT, 8, TS_SEG, false, false);
			ret |= try_segment_to(p, DUT, 8, 2 * TS_SEG, false, false);
			tied = ret == 0 && before != 0 && (yields || segments_got(p) == 3);
		}
		TEST_ASSERT(tied, "no tie with %u", nodes[i]);
		EXPECT(p, 0x55, 0xE8, 0x80);
		TEST_ASSERT(segments_got(p) == (yields ? before : 3), "to %u", nodes[i]);
		if (yields) {
			TEST_ASSERT(before < 3, "nothing left to abort");
			p->log_len = 0;
			k_sleep(TS_RX_WAIT);
			TEST_ASSERT(segments_got(p) == 3, "datagram lost");
		}
		first = find(p, (const uint8_t[]){0x55, 0xC0}, 2);
		TEST_ASSERT(first != NULL, "first is NULL");
		send_from(p, DUT, (const uint8_t[]){0x55, 0xE8, first->data[3]}, 3);
	}

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_tie");
}

/** Pauses between segments (G.9959 clause 10.1.2.2). Segment Wait: a pause of 100 ms for each
 * pending segment, then the datagram from its first segment (clause 10.1.3.5.3).
 */
static void test_transport_service_wait(void)
{
	int err;
	TEST_START("transport_service_wait");
	before();

	const struct logged *first;

	datagram_init();
	ctl.log_len = 0;
	err = zwave_cc_send(CTL, ZWAVE_SEC_NONE, datagram, sizeof(datagram));
	TEST_ASSERT(err == 0, "zwave_cc_send failed (err %d)", err);
	/* Three segments take some 60 ms, and the two pauses 35 ms each. */
	k_sleep(K_MSEC(90));
	TEST_ASSERT(segments_got(&ctl) == 2, "no pause between segments");
	k_sleep(SETTLE);
	TEST_ASSERT(segments_got(&ctl) == 3, "segments_got(&ctl) is not 3");
	CTL_SEND(0x55, 0xF0, 0x04);
	k_sleep(K_MSEC(150));
	TEST_ASSERT(segments_got(&ctl) == 0, "no pause");
	k_sleep(K_MSEC(300));
	TEST_ASSERT(segments_got(&ctl) == 3, "segments_got(&ctl) is not 3");
	first = find(&ctl, (const uint8_t[]){0x55, 0xC0}, 2);
	TEST_ASSERT(first != NULL, "first is NULL");
	CTL_SEND(0x55, 0xE8, first->data[3]);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_wait");
}

static const struct bst_test_instance app_transport_service_tests[] = {
	{.test_id = "transport_service_fcs", .test_main_f = test_transport_service_fcs},
	{.test_id = "transport_service_receive", .test_main_f = test_transport_service_receive},
	{.test_id = "transport_service_extension", .test_main_f = test_transport_service_extension},
	{.test_id = "transport_service_broadcast", .test_main_f = test_transport_service_broadcast},
	{.test_id = "transport_service_lost_segment",
	 .test_main_f = test_transport_service_lost_segment},
	{.test_id = "transport_service_lost_first",
	 .test_main_f = test_transport_service_lost_first},
	{.test_id = "transport_service_lost_last", .test_main_f = test_transport_service_lost_last},
	{.test_id = "transport_service_busy", .test_main_f = test_transport_service_busy},
	{.test_id = "transport_service_send", .test_main_f = test_transport_service_send},
	{.test_id = "transport_service_tie", .test_main_f = test_transport_service_tie},
	{.test_id = "transport_service_wait", .test_main_f = test_transport_service_wait},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_app_transport_service_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, app_transport_service_tests);
}
