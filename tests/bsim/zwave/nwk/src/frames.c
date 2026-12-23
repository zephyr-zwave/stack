/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Tests of the routing header and Node Information Frame encodings (5006).
 */

#include <string.h>
#include <zephyr/ztest.h>

#include "nwk_internal.h"

/** 5006 Figure 4.13: the routed frame from NodeID 1 over repeaters 2 and 3, Hops 0. */
ZTEST(zwave_nwk_frames, test_rhdr_figure_4_13)
{
	static const uint8_t expected[] = {0x00, 0x20, 0x02, 0x03};
	struct zwave_nwk_rhdr h = {.repeaters = 2, .repeater = {2, 3}};
	struct zwave_nwk_rhdr d;
	uint8_t buf[16];

	zassert_equal(zwave_nwk_rhdr_encode(&h, buf, sizeof(buf)), sizeof(expected));
	zassert_mem_equal(buf, expected, sizeof(expected));
	zassert_equal(zwave_nwk_rhdr_decode(buf, sizeof(expected), false, &d), sizeof(expected));
	zassert_equal(d.repeaters, 2);
	zassert_equal(d.hops, 0);
	zassert_false(d.reply || d.r_ack || d.r_err);
	zassert_mem_equal(d.repeater, h.repeater, 2);
}

/** 5006 Table 4.6: channel configuration 3 has Destination Wake Up after the repeaters. */
ZTEST(zwave_nwk_frames, test_rhdr_ch3)
{
	static const uint8_t expected[] = {0x00, 0x20, 0x02, 0x03, 0x02};
	const struct zwave_nwk_rhdr h = {.ch3 = true,
					 .dst_wake_up = ZWAVE_NWK_DST_WAKE_UP_FRAGMENTED,
					 .speed_modified = true,
					 .repeaters = 2,
					 .repeater = {2, 3}};
	struct zwave_nwk_rhdr d;
	uint8_t buf[16];

	zassert_equal(zwave_nwk_rhdr_encode(&h, buf, sizeof(buf)), sizeof(expected));
	zassert_mem_equal(buf, expected, sizeof(expected));
	zassert_equal(zwave_nwk_rhdr_encode(&h, buf, sizeof(expected) - 1), -ENOMEM);
	zassert_equal(zwave_nwk_rhdr_decode(expected, sizeof(expected), true, &d),
		      sizeof(expected));
	zassert_true(d.ch3);
	zassert_equal(d.dst_wake_up, ZWAVE_NWK_DST_WAKE_UP_FRAGMENTED);
	zassert_mem_equal(d.repeater, h.repeater, 2);
	zassert_equal(zwave_nwk_rhdr_decode(expected, sizeof(expected) - 1, true, &d), -EBADMSG);
}

/** Routed Acknowledgement and Routed Error subfields (5006 Tables 4.12, 4.13). */
ZTEST(zwave_nwk_frames, test_rhdr_reply)
{
	struct zwave_nwk_rhdr ack = {.r_ack = true,
				     .reply = true,
				     .repeaters = 1,
				     .hops = ZWAVE_NWK_HOPS_AT_SOURCE,
				     .repeater = {5}};
	struct zwave_nwk_rhdr err = {.r_err = true,
				     .reply = true,
				     .failed_hop = 1,
				     .repeaters = 2,
				     .hops = 0,
				     .repeater = {5, 6}};
	struct zwave_nwk_rhdr d;
	uint8_t buf[16];

	zassert_equal(zwave_nwk_rhdr_encode(&ack, buf, sizeof(buf)), 3);
	zassert_equal(buf[0], 0x03);
	zassert_equal(buf[1], 0x1f);
	zwave_nwk_rhdr_decode(buf, 3, false, &d);
	zassert_true(d.r_ack && d.reply);
	zassert_equal(d.hops, ZWAVE_NWK_HOPS_AT_SOURCE);

	zassert_equal(zwave_nwk_rhdr_encode(&err, buf, sizeof(buf)), 4);
	zassert_equal(buf[0], 0x15, "Failed Hop 1, R-Err, Direction: %02x", buf[0]);
	zwave_nwk_rhdr_decode(buf, 4, false, &d);
	zassert_true(d.r_err);
	zassert_equal(d.failed_hop, 1);
}

/** An extended header (5006 clause 4.2.2.2.2) and malformed headers. */
ZTEST(zwave_nwk_frames, test_rhdr_ext_and_bad)
{
	static const uint8_t rssi[] = {0x7f, 0x7f, 0x7f, 0x7f};
	struct zwave_nwk_rhdr h = {.r_ack = true,
				   .reply = true,
				   .repeaters = 1,
				   .repeater = {5},
				   .ext_type = 1,
				   .ext_len = sizeof(rssi),
				   .ext_body = rssi};
	struct zwave_nwk_rhdr d;
	uint8_t buf[16];
	int len = zwave_nwk_rhdr_encode(&h, buf, sizeof(buf));

	zassert_equal(len, 8);
	zassert_equal(buf[3], 0x41);
	zassert_equal(zwave_nwk_rhdr_decode(buf, len, false, &d), len);
	zassert_equal(d.ext_type, 1);
	zassert_mem_equal(d.ext_body, rssi, sizeof(rssi));
	zassert_equal(zwave_nwk_rhdr_decode(buf, len - 1, false, &d), -EBADMSG,
		      "truncated extension");

	buf[1] = 0x00;
	zassert_equal(zwave_nwk_rhdr_decode(buf, len, false, &d), -EBADMSG, "no repeaters");
	buf[1] = 0x50;
	zassert_equal(zwave_nwk_rhdr_decode(buf, len, false, &d), -EBADMSG, "five repeaters");
	h.repeaters = 0;
	zassert_equal(zwave_nwk_rhdr_encode(&h, buf, sizeof(buf)), -EINVAL);
}

/** The Node Information Frame of an AL routing end node (5006 Table 4.25). */
ZTEST(zwave_nwk_frames, test_nif)
{
	static const uint8_t ccs[] = {0x5e, 0x25, 0x86};
	static const struct zwave_nwk_node_info info = {
		.generic = 0x10,
		.specific = 0x01,
		.cmd_classes = ccs,
		.cmd_classes_len = sizeof(ccs),
	};
	uint8_t expected[] = {0x01, 0x01, 0xdb, 0x9c, 0x01, 0x10, 0x01, 0x5e, 0x25, 0x86};
	struct zwave_nwk_node_info fl = info;
	uint8_t buf[64];

	zassert_equal(zwave_nwk_nif_encode(&info, false, buf, sizeof(buf)), sizeof(expected));
	zassert_mem_equal(buf, expected, sizeof(expected));

	/* Channel configuration 3 has 100 kbit/s only, and there are no beams yet. */
	expected[2] = 0xc3;
	expected[3] = 0x8c;
	zassert_equal(zwave_nwk_nif_encode(&info, true, buf, sizeof(buf)), sizeof(expected));
	zassert_mem_equal(buf, expected, sizeof(expected));
	expected[3] = 0x9c;

	/* An FL node neither listens nor repeats, and says how often it wakes up. */
	fl.fl_interval_ms = ZWAVE_MAC_FL_1000MS;
	expected[2] = 0x1b;
	expected[3] = 0xdc;
	zassert_equal(zwave_nwk_nif_encode(&fl, false, buf, sizeof(buf)), sizeof(expected));
	zassert_mem_equal(buf, expected, sizeof(expected));
	fl.fl_interval_ms = ZWAVE_MAC_FL_250MS;
	expected[3] = 0xbc;
	zassert_equal(zwave_nwk_nif_encode(&fl, false, buf, sizeof(buf)), sizeof(expected));
	zassert_mem_equal(buf, expected, sizeof(expected));
}

/** A controller's NIF has a Basic Device Type; every NIF decodes to what it was made of. */
ZTEST(zwave_nwk_frames, test_nif_decode)
{
	static const uint8_t ccs[] = {0x5e, 0x25};
	const uint8_t expected[] = {0x01, 0x01, 0xdb, 0x96, 0x01, 0x02, 0x02, 0x07, 0x5e, 0x25};
	/* No Specific Device Class, no Command Classes. */
	const uint8_t shortest[] = {0x01, 0x01, 0x53, 0x20, 0x00, 0x10};
	struct zwave_nwk_node_info info = {
		.basic = ZWAVE_NWK_BASIC_STATIC_CONTROLLER,
		.generic = 0x02,
		.specific = 0x07,
		.cmd_classes = ccs,
		.cmd_classes_len = sizeof(ccs),
	};
	struct zwave_ctl_nif nif;
	uint8_t buf[64];
	int len = zwave_nwk_nif_encode(&info, false, buf, sizeof(buf));

	zassert_equal(len, sizeof(expected));
	zassert_mem_equal(buf, expected, sizeof(expected));
	zassert_ok(zwave_nwk_nif_decode(buf, len, &nif));
	zassert_equal(nif.node.basic, ZWAVE_NWK_BASIC_STATIC_CONTROLLER);
	zassert_equal(nif.node.generic, info.generic);
	zassert_equal(nif.node.specific, info.specific);
	zassert_true(zwave_ctl_node_listening(&nif.node));
	zassert_equal(nif.cmd_classes_len, sizeof(ccs));
	zassert_mem_equal(nif.cmd_classes, ccs, sizeof(ccs));

	zassert_ok(zwave_nwk_nif_decode(shortest, sizeof(shortest), &nif));
	zassert_equal(nif.node.basic, ZWAVE_NWK_BASIC_END_NODE);
	zassert_equal(nif.node.generic, 0x10);
	zassert_equal(nif.node.specific, 0);
	zassert_equal(nif.cmd_classes_len, 0);
	zassert_false(zwave_ctl_node_listening(&nif.node));
	zassert_equal(zwave_ctl_node_fl_interval_ms(&nif.node), ZWAVE_MAC_FL_250MS);

	for (int n = 0; n < sizeof(shortest); n++) {
		zassert_equal(zwave_nwk_nif_decode(shortest, n, &nif), -EBADMSG);
	}
	/* Cut before the Specific Device Class. */
	zassert_equal(zwave_nwk_nif_decode(expected, 7, &nif), -EBADMSG);
}

ZTEST_SUITE(zwave_nwk_frames, NULL, NULL, NULL, NULL, NULL);
