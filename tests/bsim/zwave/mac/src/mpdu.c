/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Tests of the MPDU codec against G.9959 clause 8.1.3.
 */

#include <string.h>
#include "zwave_test.h"
#include <zephyr/zwave/mac.h>

/** HomeID used by the tests. */
#define HOME_ID 0xC0FFEE01

/** aMacMaxMSDUSizeR1/R2 (G.9959 Table 8-18). */
#define MAX_MSDU_R1_R2       54
/** aMacMaxMSDUSizeMultiR1/R2. */
#define MAX_MSDU_MULTI_R1_R2 25
/** aMacMaxMSDUSizeR3. */
#define MAX_MSDU_R3          158
/** aMacMaxMSDUSizeMultiR3. */
#define MAX_MSDU_MULTI_R3    129

/** Basic Set 0xFF, as sent over the air in milestone 1. */
static const uint8_t basic_set[] = {0x20, 0x01, 0xff};

/** That frame at R2 from node 1 to node 2, ACK requested, sequence 1, without FCS. */
static const uint8_t basic_set_r2[] = {0xc0, 0xff, 0xee, 0x01, 0x01, 0x41,
				       0x01, 0x0d, 0x02, 0x20, 0x01, 0xff};

/** Encoding places every MHR field as in Figures 8-5 and 8-11; Length counts the FCS. */
static void test_mpdu_encode_singlecast(void)
{
	TEST_START("mpdu_encode_singlecast");

	struct zwave_mac_frame f = {
		.home_id = HOME_ID,
		.src = 1,
		.dst = 2,
		.header_type = ZWAVE_MAC_HDR_SINGLECAST,
		.ack_req = true,
		.seq = 1,
		.payload = basic_set,
		.payload_len = sizeof(basic_set),
	};
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];

	TEST_ASSERT(zwave_mac_encode(&f, ZWAVE_RADIO_RATE_R2, buf, sizeof(buf)) ==
			    sizeof(basic_set_r2),
		    "zwave_mac_encode(&f, ZWAVE_RADIO_RATE_R2, buf, sizeof(buf)) is not "
		    "sizeof(basic_set_r2)");
	TEST_ASSERT(memcmp(buf, basic_set_r2, sizeof(basic_set_r2)) == 0,
		    "buf differs from basic_set_r2");

	/* At R3 the FCS is a 2-byte CRC, so Length is one more. */
	TEST_ASSERT(zwave_mac_encode(&f, ZWAVE_RADIO_RATE_R3, buf, sizeof(buf)) ==
			    sizeof(basic_set_r2),
		    "zwave_mac_encode(&f, ZWAVE_RADIO_RATE_R3, buf, sizeof(buf)) is not "
		    "sizeof(basic_set_r2)");
	TEST_ASSERT(buf[7] == sizeof(basic_set_r2) + ZWAVE_RADIO_FCS_SIZE_R3,
		    "buf[7] is %lld, not sizeof(basic_set_r2) + ZWAVE_RADIO_FCS_SIZE_R3",
		    (long long)(buf[7]));

	/* Every frame control flag, beam information and sequence number. */
	f.routed = true;
	f.low_power = true;
	f.speed_modified = true;
	f.ack_req = false;
	f.beam_info = 0x2;
	f.seq = 0xf;
	zwave_mac_encode(&f, ZWAVE_RADIO_RATE_R2, buf, sizeof(buf));
	TEST_ASSERT(buf[5] == 0xb1, "frame control 0: %02x", buf[5]);
	TEST_ASSERT(buf[6] == 0x4f, "frame control 1: %02x", buf[6]);

	ZWAVE_TEST_PASS_AND_EXIT("mpdu_encode_singlecast");
}

/** Decoding reverses encoding. */
static void test_mpdu_decode_singlecast(void)
{
	int err;
	TEST_START("mpdu_decode_singlecast");

	struct zwave_mac_frame f;

	err = zwave_mac_decode(basic_set_r2, sizeof(basic_set_r2), ZWAVE_RADIO_RATE_R2, false, &f);
	TEST_ASSERT(err == 0, "zwave_mac_decode failed (err %d)", err);
	TEST_ASSERT(f.home_id == HOME_ID, "f.home_id is %lld, not HOME_ID", (long long)(f.home_id));
	TEST_ASSERT(f.src == 1, "f.src is %lld, not 1", (long long)(f.src));
	TEST_ASSERT(f.dst == 2, "f.dst is %lld, not 2", (long long)(f.dst));
	TEST_ASSERT(f.header_type == ZWAVE_MAC_HDR_SINGLECAST,
		    "f.header_type is %lld, not ZWAVE_MAC_HDR_SINGLECAST",
		    (long long)(f.header_type));
	TEST_ASSERT(f.ack_req, "f.ack_req is false");
	TEST_ASSERT(!(f.routed || f.low_power || f.speed_modified),
		    "f.routed || f.low_power || f.speed_modified is true");
	TEST_ASSERT(f.seq == 1, "f.seq is %lld, not 1", (long long)(f.seq));
	TEST_ASSERT(f.payload_len == sizeof(basic_set),
		    "f.payload_len is %lld, not sizeof(basic_set)", (long long)(f.payload_len));
	TEST_ASSERT(memcmp(f.payload, basic_set, sizeof(basic_set)) == 0,
		    "f.payload differs from basic_set");
	TEST_ASSERT(f.mcast_mask == NULL, "f.mcast_mask is not NULL");

	ZWAVE_TEST_PASS_AND_EXIT("mpdu_decode_singlecast");
}

/** Length checks of clause 8.1.5.1.3.1, and a Length field that disagrees with the frame. */
static void test_mpdu_decode_length(void)
{
	int err;
	TEST_START("mpdu_decode_length");

	uint8_t buf[sizeof(basic_set_r2)];
	struct zwave_mac_frame f;

	memcpy(buf, basic_set_r2, sizeof(buf));
	TEST_ASSERT(zwave_mac_decode(buf, sizeof(buf), ZWAVE_RADIO_RATE_R3, false, &f) == -EBADMSG,
		    "R2 Length accepted at R3");
	buf[7]++;
	err = zwave_mac_decode(buf, sizeof(buf), ZWAVE_RADIO_RATE_R2, false, &f);
	TEST_ASSERT(err == -EBADMSG, "zwave_mac_decode returned %d, not -EBADMSG", err);
	TEST_ASSERT(zwave_mac_decode(buf, 8, ZWAVE_RADIO_RATE_R2, false, &f) == -EBADMSG,
		    "short MHR");

	ZWAVE_TEST_PASS_AND_EXIT("mpdu_decode_length");
}

/** aMacMaxMSDUSizeX bounds both encoding and decoding (G.9959 Table 8-18). */
static void test_mpdu_max_msdu(void)
{
	TEST_START("mpdu_max_msdu");

	static const uint8_t mask[ZWAVE_MAC_MCAST_MASK_SIZE];
	static const uint8_t payload[ZWAVE_RADIO_MAX_FRAME_SIZE];
	static const struct {
		enum zwave_radio_rate rate;
		const uint8_t *mask;
		uint8_t max;
		bool ch3;
	} cases[] = {
		{ZWAVE_RADIO_RATE_R1, NULL, MAX_MSDU_R1_R2},
		{ZWAVE_RADIO_RATE_R2, NULL, MAX_MSDU_R1_R2},
		{ZWAVE_RADIO_RATE_R3, NULL, MAX_MSDU_R3},
		{ZWAVE_RADIO_RATE_R1, mask, MAX_MSDU_MULTI_R1_R2},
		{ZWAVE_RADIO_RATE_R2, mask, MAX_MSDU_MULTI_R1_R2},
		{ZWAVE_RADIO_RATE_R3, mask, MAX_MSDU_MULTI_R3},
		{ZWAVE_RADIO_RATE_R3, NULL, MAX_MSDU_R3, true},
		{ZWAVE_RADIO_RATE_R3, mask, MAX_MSDU_MULTI_R3, true},
	};
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	struct zwave_mac_frame f = {.home_id = HOME_ID, .src = 1, .dst = 2, .payload = payload};
	struct zwave_mac_frame d;

	for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
		int len;

		f.ch3 = cases[i].ch3;
		f.mcast_mask = cases[i].mask;
		f.header_type = cases[i].mask ? ZWAVE_MAC_HDR_MULTICAST : ZWAVE_MAC_HDR_SINGLECAST;
		f.payload_len = cases[i].max;
		len = zwave_mac_encode(&f, cases[i].rate, buf, sizeof(buf));
		TEST_ASSERT(len > 0, "case %zu", i);
		TEST_ASSERT(len <= ZWAVE_RADIO_MAX_FRAME_SIZE, "case %zu", i);
		TEST_ASSERT(zwave_mac_decode(buf, len, cases[i].rate, cases[i].ch3, &d) == 0,
			    "case %zu", i);
		TEST_ASSERT(d.payload_len == cases[i].max, "case %zu", i);

		f.payload_len++;
		TEST_ASSERT(zwave_mac_encode(&f, cases[i].rate, buf, sizeof(buf)) == -EMSGSIZE,
			    "case %zu", i);
	}

	ZWAVE_TEST_PASS_AND_EXIT("mpdu_max_msdu");
}

/** A multicast MPDU carries offset 0 and 29 mask bytes (Figure 8-14). */
static void test_mpdu_multicast_encode(void)
{
	int err;
	TEST_START("mpdu_multicast_encode");

	uint8_t mask[ZWAVE_MAC_MCAST_MASK_SIZE] = {0x02};
	struct zwave_mac_frame f = {
		.home_id = HOME_ID,
		.src = 1,
		.header_type = ZWAVE_MAC_HDR_MULTICAST,
		.mcast_mask = mask,
		.payload = basic_set,
		.payload_len = sizeof(basic_set),
	};
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	struct zwave_mac_frame d;
	int len = zwave_mac_encode(&f, ZWAVE_RADIO_RATE_R2, buf, sizeof(buf));

	TEST_ASSERT(buf[8] == ZWAVE_MAC_MCAST_MASK_SIZE, "multicast control %02x", buf[8]);
	err = zwave_mac_decode(buf, len, ZWAVE_RADIO_RATE_R2, false, &d);
	TEST_ASSERT(err == 0, "zwave_mac_decode failed (err %d)", err);
	TEST_ASSERT(d.header_type == ZWAVE_MAC_HDR_MULTICAST,
		    "d.header_type is %lld, not ZWAVE_MAC_HDR_MULTICAST",
		    (long long)(d.header_type));
	TEST_ASSERT(d.mcast_mask_len == ZWAVE_MAC_MCAST_MASK_SIZE,
		    "d.mcast_mask_len is %lld, not ZWAVE_MAC_MCAST_MASK_SIZE",
		    (long long)(d.mcast_mask_len));
	TEST_ASSERT(zwave_mac_mcast_has(&d, 2), "zwave_mac_mcast_has(&d, 2) is false");
	TEST_ASSERT(!zwave_mac_mcast_has(&d, 1), "zwave_mac_mcast_has(&d, 1 is true");
	TEST_ASSERT(d.payload_len == sizeof(basic_set),
		    "d.payload_len is %lld, not sizeof(basic_set)", (long long)(d.payload_len));

	ZWAVE_TEST_PASS_AND_EXIT("mpdu_multicast_encode");
}

/** The clause 8.1.3.6.1 example, and the Address offset field of Table 8-16. */
static void test_mpdu_multicast_mask(void)
{
	int err;
	TEST_START("mpdu_multicast_mask");

	/* Address offset 1 (32), 2 mask bytes, both 0xC5. */
	static const uint8_t hdr[] = {0xc0, 0xff, 0xee, 0x01, 0x01, 0x02,
				      0x01, 0x0c, 0x22, 0xc5, 0xc5};
	static const uint8_t members[] = {1, 3, 7, 8, 9, 11, 15, 16};
	struct zwave_mac_frame f;
	int n = 0;

	err = zwave_mac_decode(hdr, sizeof(hdr), ZWAVE_RADIO_RATE_R2, false, &f);
	TEST_ASSERT(err == 0, "zwave_mac_decode failed (err %d)", err);
	TEST_ASSERT(f.mcast_offset == 32, "f.mcast_offset is %lld, not 32",
		    (long long)(f.mcast_offset));
	TEST_ASSERT(f.mcast_mask_len == 2, "f.mcast_mask_len is %lld, not 2",
		    (long long)(f.mcast_mask_len));
	for (int id = 1; id <= ZWAVE_NODE_ID_MAX; id++) {
		bool expected = false;

		for (size_t i = 0; i < ARRAY_SIZE(members); i++) {
			expected |= id == members[i] + f.mcast_offset;
		}
		TEST_ASSERT(zwave_mac_mcast_has(&f, id) == expected, "node %d", id);
		n += expected;
	}
	TEST_ASSERT(n == ARRAY_SIZE(members), "n is %lld, not ARRAY_SIZE(members)", (long long)(n));

	ZWAVE_TEST_PASS_AND_EXIT("mpdu_multicast_mask");
}

/** Reserved header types are dropped (5011 clauses 3.31 and 3.33). */
static void test_mpdu_reserved_header_type(void)
{
	TEST_START("mpdu_reserved_header_type");

	/* With 1 as the byte after Length, valid both as a DstNodeID and as a multicast control. */
	uint8_t hdr[] = {0xc0, 0xff, 0xee, 0x01, 0x01, 0x00, 0x01, 0x0b, 0x01, 0x01};
	struct zwave_mac_frame f;

	for (uint8_t type = 0; type <= 0xf; type++) {
		bool known = type == ZWAVE_MAC_HDR_SINGLECAST || type == ZWAVE_MAC_HDR_MULTICAST ||
			     type == ZWAVE_MAC_HDR_ACK || type == ZWAVE_MAC_HDR_EXPLORE;

		hdr[5] = type;
		TEST_ASSERT(zwave_mac_decode(hdr, sizeof(hdr), ZWAVE_RADIO_RATE_R2, false, &f) ==
				    (known ? 0 : -EBADMSG),
			    "type %u", type);
	}

	ZWAVE_TEST_PASS_AND_EXIT("mpdu_reserved_header_type");
}

/** Channel configuration 3 moves the flags and has a whole byte of sequence (Figure 8-12). */
static void test_mpdu_ch3_singlecast(void)
{
	int err;
	TEST_START("mpdu_ch3_singlecast");

	static const uint8_t expected[] = {0xc0, 0xff, 0xee, 0x01, 0x01, 0x81, 0x00,
					   0x0f, 0xa5, 0x02, 0x20, 0x01, 0xff};
	struct zwave_mac_frame f = {
		.ch3 = true,
		.home_id = HOME_ID,
		.src = 1,
		.dst = 2,
		.header_type = ZWAVE_MAC_HDR_SINGLECAST,
		.ack_req = true,
		.seq = 0xa5,
		.payload = basic_set,
		.payload_len = sizeof(basic_set),
	};
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	struct zwave_mac_frame d;

	TEST_ASSERT(zwave_mac_encode(&f, ZWAVE_RADIO_RATE_R3, buf, sizeof(buf)) == sizeof(expected),
		    "zwave_mac_encode(&f, ZWAVE_RADIO_RATE_R3, buf, sizeof(buf)) is not "
		    "sizeof(expected)");
	TEST_ASSERT(memcmp(buf, expected, sizeof(expected)) == 0, "buf differs from expected");
	err = zwave_mac_decode(buf, sizeof(expected), ZWAVE_RADIO_RATE_R3, true, &d);
	TEST_ASSERT(err == 0, "zwave_mac_decode failed (err %d)", err);
	TEST_ASSERT(d.ch3 && d.ack_req, "d.ch3 && d.ack_req is false");
	TEST_ASSERT(!(d.routed || d.low_power), "d.routed || d.low_power is true");
	TEST_ASSERT(d.header_type == ZWAVE_MAC_HDR_SINGLECAST,
		    "d.header_type is %lld, not ZWAVE_MAC_HDR_SINGLECAST",
		    (long long)(d.header_type));
	TEST_ASSERT(d.dst == f.dst, "d.dst is %lld, not f.dst", (long long)(d.dst));
	TEST_ASSERT(d.seq == f.seq, "d.seq is %lld, not f.seq", (long long)(d.seq));
	TEST_ASSERT(d.payload_len == sizeof(basic_set),
		    "d.payload_len is %lld, not sizeof(basic_set)", (long long)(d.payload_len));
	TEST_ASSERT(memcmp(d.payload, basic_set, sizeof(basic_set)) == 0,
		    "d.payload differs from basic_set");
	TEST_ASSERT(zwave_mac_decode(buf, 9, ZWAVE_RADIO_RATE_R3, true, &d) == -EBADMSG,
		    "short MHR");

	/* A routed frame has a header type of its own (5006 Table 4.3). */
	f.ack_req = false;
	f.routed = true;
	f.low_power = true;
	f.beam_info = 0x4;
	zwave_mac_encode(&f, ZWAVE_RADIO_RATE_R3, buf, sizeof(buf));
	TEST_ASSERT(buf[5] == 0x48, "frame control 0: %02x", buf[5]);
	TEST_ASSERT(buf[6] == 0x40, "frame control 1: %02x", buf[6]);
	err = zwave_mac_decode(buf, sizeof(expected), ZWAVE_RADIO_RATE_R3, true, &d);
	TEST_ASSERT(err == 0, "zwave_mac_decode failed (err %d)", err);
	TEST_ASSERT(d.routed && d.low_power, "d.routed && d.low_power is false");
	TEST_ASSERT(d.header_type == ZWAVE_MAC_HDR_SINGLECAST,
		    "d.header_type is %lld, not ZWAVE_MAC_HDR_SINGLECAST",
		    (long long)(d.header_type));
	TEST_ASSERT(d.beam_info == 0x4, "d.beam_info is %lld, not 0x4", (long long)(d.beam_info));

	ZWAVE_TEST_PASS_AND_EXIT("mpdu_ch3_singlecast");
}

/** A multicast in channel configuration 3 has its control byte after the sequence number. */
static void test_mpdu_ch3_multicast(void)
{
	int err;
	TEST_START("mpdu_ch3_multicast");

	uint8_t mask[ZWAVE_MAC_MCAST_MASK_SIZE] = {0x02};
	struct zwave_mac_frame f = {
		.ch3 = true,
		.home_id = HOME_ID,
		.src = 1,
		.header_type = ZWAVE_MAC_HDR_MULTICAST,
		.seq = 0x10,
		.mcast_mask = mask,
		.payload = basic_set,
		.payload_len = sizeof(basic_set),
	};
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	struct zwave_mac_frame d;
	int len = zwave_mac_encode(&f, ZWAVE_RADIO_RATE_R3, buf, sizeof(buf));

	TEST_ASSERT(buf[8] == f.seq, "buf[8] is %lld, not f.seq", (long long)(buf[8]));
	TEST_ASSERT(buf[9] == ZWAVE_MAC_MCAST_MASK_SIZE, "multicast control %02x", buf[9]);
	err = zwave_mac_decode(buf, len, ZWAVE_RADIO_RATE_R3, true, &d);
	TEST_ASSERT(err == 0, "zwave_mac_decode failed (err %d)", err);
	TEST_ASSERT(zwave_mac_mcast_has(&d, 2), "zwave_mac_mcast_has(&d, 2) is false");
	TEST_ASSERT(!zwave_mac_mcast_has(&d, 1), "zwave_mac_mcast_has(&d, 1 is true");
	TEST_ASSERT(memcmp(d.payload, basic_set, sizeof(basic_set)) == 0,
		    "d.payload differs from basic_set");

	ZWAVE_TEST_PASS_AND_EXIT("mpdu_ch3_multicast");
}

static const struct bst_test_instance mpdu_tests[] = {
	{.test_id = "mpdu_encode_singlecast", .test_main_f = test_mpdu_encode_singlecast},
	{.test_id = "mpdu_decode_singlecast", .test_main_f = test_mpdu_decode_singlecast},
	{.test_id = "mpdu_decode_length", .test_main_f = test_mpdu_decode_length},
	{.test_id = "mpdu_max_msdu", .test_main_f = test_mpdu_max_msdu},
	{.test_id = "mpdu_multicast_encode", .test_main_f = test_mpdu_multicast_encode},
	{.test_id = "mpdu_multicast_mask", .test_main_f = test_mpdu_multicast_mask},
	{.test_id = "mpdu_reserved_header_type", .test_main_f = test_mpdu_reserved_header_type},
	{.test_id = "mpdu_ch3_singlecast", .test_main_f = test_mpdu_ch3_singlecast},
	{.test_id = "mpdu_ch3_multicast", .test_main_f = test_mpdu_ch3_multicast},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_mpdu_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, mpdu_tests);
}
