/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Tests of the routing header and Node Information Frame encodings (5006).
 */

#include <string.h>
#include "zwave_test.h"

#include "nwk_internal.h"

/** 5006 Figure 4.13: the routed frame from NodeID 1 over repeaters 2 and 3, Hops 0. */
static void test_frames_rhdr_figure_4_13(void)
{
	TEST_START("frames_rhdr_figure_4_13");

	static const uint8_t expected[] = {0x00, 0x20, 0x02, 0x03};
	struct zwave_nwk_rhdr h = {.repeaters = 2, .repeater = {2, 3}};
	struct zwave_nwk_rhdr d;
	uint8_t buf[16];

	TEST_ASSERT_NO_MSG(zwave_nwk_rhdr_encode(&h, buf, sizeof(buf)) == sizeof(expected));
	TEST_ASSERT_NO_MSG(memcmp(buf, expected, sizeof(expected)) == 0);
	TEST_ASSERT_NO_MSG(zwave_nwk_rhdr_decode(buf, sizeof(expected), false, &d) ==
			   sizeof(expected));
	TEST_ASSERT_NO_MSG(d.repeaters == 2);
	TEST_ASSERT_NO_MSG(d.hops == 0);
	TEST_ASSERT_NO_MSG(!(d.reply || d.r_ack || d.r_err));
	TEST_ASSERT_NO_MSG(memcmp(d.repeater, h.repeater, 2) == 0);

	ZWAVE_TEST_PASS_AND_EXIT("frames_rhdr_figure_4_13");
}

/** 5006 Table 4.6: channel configuration 3 has Destination Wake Up after the repeaters. */
static void test_frames_rhdr_ch3(void)
{
	TEST_START("frames_rhdr_ch3");

	static const uint8_t expected[] = {0x00, 0x20, 0x02, 0x03, 0x02};
	const struct zwave_nwk_rhdr h = {.ch3 = true,
					 .dst_wake_up = ZWAVE_NWK_DST_WAKE_UP_FRAGMENTED,
					 .speed_modified = true,
					 .repeaters = 2,
					 .repeater = {2, 3}};
	struct zwave_nwk_rhdr d;
	uint8_t buf[16];

	TEST_ASSERT_NO_MSG(zwave_nwk_rhdr_encode(&h, buf, sizeof(buf)) == sizeof(expected));
	TEST_ASSERT_NO_MSG(memcmp(buf, expected, sizeof(expected)) == 0);
	TEST_ASSERT_NO_MSG(zwave_nwk_rhdr_encode(&h, buf, sizeof(expected) - 1) == -ENOMEM);
	TEST_ASSERT_NO_MSG(zwave_nwk_rhdr_decode(expected, sizeof(expected), true, &d) ==
			   sizeof(expected));
	TEST_ASSERT_NO_MSG(d.ch3);
	TEST_ASSERT_NO_MSG(d.dst_wake_up == ZWAVE_NWK_DST_WAKE_UP_FRAGMENTED);
	TEST_ASSERT_NO_MSG(memcmp(d.repeater, h.repeater, 2) == 0);
	TEST_ASSERT_NO_MSG(zwave_nwk_rhdr_decode(expected, sizeof(expected) - 1, true, &d) ==
			   -EBADMSG);

	ZWAVE_TEST_PASS_AND_EXIT("frames_rhdr_ch3");
}

/** Routed Acknowledgement and Routed Error subfields (5006 Tables 4.12, 4.13). */
static void test_frames_rhdr_reply(void)
{
	TEST_START("frames_rhdr_reply");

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

	TEST_ASSERT_NO_MSG(zwave_nwk_rhdr_encode(&ack, buf, sizeof(buf)) == 3);
	TEST_ASSERT_NO_MSG(buf[0] == 0x03);
	TEST_ASSERT_NO_MSG(buf[1] == 0x1f);
	zwave_nwk_rhdr_decode(buf, 3, false, &d);
	TEST_ASSERT_NO_MSG(d.r_ack && d.reply);
	TEST_ASSERT_NO_MSG(d.hops == ZWAVE_NWK_HOPS_AT_SOURCE);

	TEST_ASSERT_NO_MSG(zwave_nwk_rhdr_encode(&err, buf, sizeof(buf)) == 4);
	TEST_ASSERT(buf[0] == 0x15, "Failed Hop 1, R-Err, Direction: %02x", buf[0]);
	zwave_nwk_rhdr_decode(buf, 4, false, &d);
	TEST_ASSERT_NO_MSG(d.r_err);
	TEST_ASSERT_NO_MSG(d.failed_hop == 1);

	ZWAVE_TEST_PASS_AND_EXIT("frames_rhdr_reply");
}

/** An extended header (5006 clause 4.2.2.2.2) and malformed headers. */
static void test_frames_rhdr_ext_and_bad(void)
{
	TEST_START("frames_rhdr_ext_and_bad");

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

	TEST_ASSERT_NO_MSG(len == 8);
	TEST_ASSERT_NO_MSG(buf[3] == 0x41);
	TEST_ASSERT_NO_MSG(zwave_nwk_rhdr_decode(buf, len, false, &d) == len);
	TEST_ASSERT_NO_MSG(d.ext_type == 1);
	TEST_ASSERT_NO_MSG(memcmp(d.ext_body, rssi, sizeof(rssi)) == 0);
	TEST_ASSERT(zwave_nwk_rhdr_decode(buf, len - 1, false, &d) == -EBADMSG,
		    "truncated extension");

	buf[1] = 0x00;
	TEST_ASSERT(zwave_nwk_rhdr_decode(buf, len, false, &d) == -EBADMSG, "no repeaters");
	buf[1] = 0x50;
	TEST_ASSERT(zwave_nwk_rhdr_decode(buf, len, false, &d) == -EBADMSG, "five repeaters");
	h.repeaters = 0;
	TEST_ASSERT_NO_MSG(zwave_nwk_rhdr_encode(&h, buf, sizeof(buf)) == -EINVAL);

	ZWAVE_TEST_PASS_AND_EXIT("frames_rhdr_ext_and_bad");
}

/** The Node Information Frame of an AL routing end node (5006 Table 4.25). */
static void test_frames_nif(void)
{
	TEST_START("frames_nif");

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

	TEST_ASSERT_NO_MSG(zwave_nwk_nif_encode(&info, false, buf, sizeof(buf)) ==
			   sizeof(expected));
	TEST_ASSERT_NO_MSG(memcmp(buf, expected, sizeof(expected)) == 0);

	/* Channel configuration 3 has 100 kbit/s only. */
	expected[2] = 0xc3;
	TEST_ASSERT_NO_MSG(zwave_nwk_nif_encode(&info, true, buf, sizeof(buf)) == sizeof(expected));
	TEST_ASSERT_NO_MSG(memcmp(buf, expected, sizeof(expected)) == 0);

	/* An FL node neither listens nor repeats, and says how often it wakes up. */
	fl.fl_interval_ms = ZWAVE_MAC_FL_1000MS;
	expected[2] = 0x1b;
	expected[3] = 0xdc;
	TEST_ASSERT_NO_MSG(zwave_nwk_nif_encode(&fl, false, buf, sizeof(buf)) == sizeof(expected));
	TEST_ASSERT_NO_MSG(memcmp(buf, expected, sizeof(expected)) == 0);
	fl.fl_interval_ms = ZWAVE_MAC_FL_250MS;
	expected[3] = 0xbc;
	TEST_ASSERT_NO_MSG(zwave_nwk_nif_encode(&fl, false, buf, sizeof(buf)) == sizeof(expected));
	TEST_ASSERT_NO_MSG(memcmp(buf, expected, sizeof(expected)) == 0);

	ZWAVE_TEST_PASS_AND_EXIT("frames_nif");
}

/** A controller's NIF has a Basic Device Type; every NIF decodes to what it was made of. */
static void test_frames_nif_decode(void)
{
	TEST_START("frames_nif_decode");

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

	TEST_ASSERT_NO_MSG(len == sizeof(expected));
	TEST_ASSERT_NO_MSG(memcmp(buf, expected, sizeof(expected)) == 0);
	TEST_ASSERT_NO_MSG(zwave_nwk_nif_decode(buf, len, &nif) == 0);
	TEST_ASSERT_NO_MSG(nif.node.basic == ZWAVE_NWK_BASIC_STATIC_CONTROLLER);
	TEST_ASSERT_NO_MSG(nif.node.generic == info.generic);
	TEST_ASSERT_NO_MSG(nif.node.specific == info.specific);
	TEST_ASSERT_NO_MSG(zwave_ctl_node_listening(&nif.node));
	TEST_ASSERT_NO_MSG(nif.cmd_classes_len == sizeof(ccs));
	TEST_ASSERT_NO_MSG(memcmp(nif.cmd_classes, ccs, sizeof(ccs)) == 0);

	TEST_ASSERT_NO_MSG(zwave_nwk_nif_decode(shortest, sizeof(shortest), &nif) == 0);
	TEST_ASSERT_NO_MSG(nif.node.basic == ZWAVE_NWK_BASIC_END_NODE);
	TEST_ASSERT_NO_MSG(nif.node.generic == 0x10);
	TEST_ASSERT_NO_MSG(nif.node.specific == 0);
	TEST_ASSERT_NO_MSG(nif.cmd_classes_len == 0);
	TEST_ASSERT_NO_MSG(!zwave_ctl_node_listening(&nif.node));
	TEST_ASSERT_NO_MSG(zwave_ctl_node_fl_interval_ms(&nif.node) == ZWAVE_MAC_FL_250MS);

	for (int n = 0; n < sizeof(shortest); n++) {
		TEST_ASSERT_NO_MSG(zwave_nwk_nif_decode(shortest, n, &nif) == -EBADMSG);
	}
	/* Cut before the Specific Device Class. */
	TEST_ASSERT_NO_MSG(zwave_nwk_nif_decode(expected, 7, &nif) == -EBADMSG);

	ZWAVE_TEST_PASS_AND_EXIT("frames_nif_decode");
}

static const struct bst_test_instance frames_tests[] = {
	{.test_id = "frames_rhdr_figure_4_13", .test_main_f = test_frames_rhdr_figure_4_13},
	{.test_id = "frames_rhdr_ch3", .test_main_f = test_frames_rhdr_ch3},
	{.test_id = "frames_rhdr_reply", .test_main_f = test_frames_rhdr_reply},
	{.test_id = "frames_rhdr_ext_and_bad", .test_main_f = test_frames_rhdr_ext_and_bad},
	{.test_id = "frames_nif", .test_main_f = test_frames_nif},
	{.test_id = "frames_nif_decode", .test_main_f = test_frames_nif_decode},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_frames_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, frames_tests);
}
