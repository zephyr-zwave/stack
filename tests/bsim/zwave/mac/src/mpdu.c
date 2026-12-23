/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Tests of the MPDU codec against G.9959 clause 8.1.3.
 */

#include <string.h>
#include <zephyr/ztest.h>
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
ZTEST(zwave_mpdu, test_encode_singlecast)
{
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

	zassert_equal(zwave_mac_encode(&f, ZWAVE_RADIO_RATE_R2, buf, sizeof(buf)),
		      sizeof(basic_set_r2));
	zassert_mem_equal(buf, basic_set_r2, sizeof(basic_set_r2));

	/* At R3 the FCS is a 2-byte CRC, so Length is one more. */
	zassert_equal(zwave_mac_encode(&f, ZWAVE_RADIO_RATE_R3, buf, sizeof(buf)),
		      sizeof(basic_set_r2));
	zassert_equal(buf[7], sizeof(basic_set_r2) + ZWAVE_RADIO_FCS_SIZE_R3);

	/* Every frame control flag, beam information and sequence number. */
	f.routed = true;
	f.low_power = true;
	f.speed_modified = true;
	f.ack_req = false;
	f.beam_info = 0x2;
	f.seq = 0xf;
	zwave_mac_encode(&f, ZWAVE_RADIO_RATE_R2, buf, sizeof(buf));
	zassert_equal(buf[5], 0xb1, "frame control 0: %02x", buf[5]);
	zassert_equal(buf[6], 0x4f, "frame control 1: %02x", buf[6]);
}

/** Decoding reverses encoding. */
ZTEST(zwave_mpdu, test_decode_singlecast)
{
	struct zwave_mac_frame f;

	zassert_ok(zwave_mac_decode(basic_set_r2, sizeof(basic_set_r2), ZWAVE_RADIO_RATE_R2, false,
				    &f));
	zassert_equal(f.home_id, HOME_ID);
	zassert_equal(f.src, 1);
	zassert_equal(f.dst, 2);
	zassert_equal(f.header_type, ZWAVE_MAC_HDR_SINGLECAST);
	zassert_true(f.ack_req);
	zassert_false(f.routed || f.low_power || f.speed_modified);
	zassert_equal(f.seq, 1);
	zassert_equal(f.payload_len, sizeof(basic_set));
	zassert_mem_equal(f.payload, basic_set, sizeof(basic_set));
	zassert_is_null(f.mcast_mask);
}

/** Length checks of clause 8.1.5.1.3.1, and a Length field that disagrees with the frame. */
ZTEST(zwave_mpdu, test_decode_length)
{
	uint8_t buf[sizeof(basic_set_r2)];
	struct zwave_mac_frame f;

	memcpy(buf, basic_set_r2, sizeof(buf));
	zassert_equal(zwave_mac_decode(buf, sizeof(buf), ZWAVE_RADIO_RATE_R3, false, &f), -EBADMSG,
		      "R2 Length accepted at R3");
	buf[7]++;
	zassert_equal(zwave_mac_decode(buf, sizeof(buf), ZWAVE_RADIO_RATE_R2, false, &f), -EBADMSG);
	zassert_equal(zwave_mac_decode(buf, 8, ZWAVE_RADIO_RATE_R2, false, &f), -EBADMSG,
		      "short MHR");
}

/** aMacMaxMSDUSizeX bounds both encoding and decoding (G.9959 Table 8-18). */
ZTEST(zwave_mpdu, test_max_msdu)
{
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
		zassert_true(len > 0, "case %zu", i);
		zassert_true(len <= ZWAVE_RADIO_MAX_FRAME_SIZE, "case %zu", i);
		zassert_ok(zwave_mac_decode(buf, len, cases[i].rate, cases[i].ch3, &d), "case %zu",
			   i);
		zassert_equal(d.payload_len, cases[i].max, "case %zu", i);

		f.payload_len++;
		zassert_equal(zwave_mac_encode(&f, cases[i].rate, buf, sizeof(buf)), -EMSGSIZE,
			      "case %zu", i);
	}
}

/** A multicast MPDU carries offset 0 and 29 mask bytes (Figure 8-14). */
ZTEST(zwave_mpdu, test_multicast_encode)
{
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

	zassert_equal(buf[8], ZWAVE_MAC_MCAST_MASK_SIZE, "multicast control %02x", buf[8]);
	zassert_ok(zwave_mac_decode(buf, len, ZWAVE_RADIO_RATE_R2, false, &d));
	zassert_equal(d.header_type, ZWAVE_MAC_HDR_MULTICAST);
	zassert_equal(d.mcast_mask_len, ZWAVE_MAC_MCAST_MASK_SIZE);
	zassert_true(zwave_mac_mcast_has(&d, 2));
	zassert_false(zwave_mac_mcast_has(&d, 1));
	zassert_equal(d.payload_len, sizeof(basic_set));
}

/** The clause 8.1.3.6.1 example, and the Address offset field of Table 8-16. */
ZTEST(zwave_mpdu, test_multicast_mask)
{
	/* Address offset 1 (32), 2 mask bytes, both 0xC5. */
	static const uint8_t hdr[] = {0xc0, 0xff, 0xee, 0x01, 0x01, 0x02,
				      0x01, 0x0c, 0x22, 0xc5, 0xc5};
	static const uint8_t members[] = {1, 3, 7, 8, 9, 11, 15, 16};
	struct zwave_mac_frame f;
	int n = 0;

	zassert_ok(zwave_mac_decode(hdr, sizeof(hdr), ZWAVE_RADIO_RATE_R2, false, &f));
	zassert_equal(f.mcast_offset, 32);
	zassert_equal(f.mcast_mask_len, 2);
	for (int id = 1; id <= ZWAVE_NODE_ID_MAX; id++) {
		bool expected = false;

		for (size_t i = 0; i < ARRAY_SIZE(members); i++) {
			expected |= id == members[i] + f.mcast_offset;
		}
		zassert_equal(zwave_mac_mcast_has(&f, id), expected, "node %d", id);
		n += expected;
	}
	zassert_equal(n, ARRAY_SIZE(members));
}

/** Reserved header types are dropped (5011 clauses 3.31 and 3.33). */
ZTEST(zwave_mpdu, test_reserved_header_type)
{
	/* With 1 as the byte after Length, valid both as a DstNodeID and as a multicast control. */
	uint8_t hdr[] = {0xc0, 0xff, 0xee, 0x01, 0x01, 0x00, 0x01, 0x0b, 0x01, 0x01};
	struct zwave_mac_frame f;

	for (uint8_t type = 0; type <= 0xf; type++) {
		bool known = type == ZWAVE_MAC_HDR_SINGLECAST || type == ZWAVE_MAC_HDR_MULTICAST ||
			     type == ZWAVE_MAC_HDR_ACK || type == ZWAVE_MAC_HDR_EXPLORE;

		hdr[5] = type;
		zassert_equal(zwave_mac_decode(hdr, sizeof(hdr), ZWAVE_RADIO_RATE_R2, false, &f),
			      known ? 0 : -EBADMSG, "type %u", type);
	}
}

/** Channel configuration 3 moves the flags and has a whole byte of sequence (Figure 8-12). */
ZTEST(zwave_mpdu, test_ch3_singlecast)
{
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

	zassert_equal(zwave_mac_encode(&f, ZWAVE_RADIO_RATE_R3, buf, sizeof(buf)),
		      sizeof(expected));
	zassert_mem_equal(buf, expected, sizeof(expected));
	zassert_ok(zwave_mac_decode(buf, sizeof(expected), ZWAVE_RADIO_RATE_R3, true, &d));
	zassert_true(d.ch3 && d.ack_req);
	zassert_false(d.routed || d.low_power);
	zassert_equal(d.header_type, ZWAVE_MAC_HDR_SINGLECAST);
	zassert_equal(d.dst, f.dst);
	zassert_equal(d.seq, f.seq);
	zassert_equal(d.payload_len, sizeof(basic_set));
	zassert_mem_equal(d.payload, basic_set, sizeof(basic_set));
	zassert_equal(zwave_mac_decode(buf, 9, ZWAVE_RADIO_RATE_R3, true, &d), -EBADMSG,
		      "short MHR");

	/* A routed frame has a header type of its own (5006 Table 4.3). */
	f.ack_req = false;
	f.routed = true;
	f.low_power = true;
	f.beam_info = 0x4;
	zwave_mac_encode(&f, ZWAVE_RADIO_RATE_R3, buf, sizeof(buf));
	zassert_equal(buf[5], 0x48, "frame control 0: %02x", buf[5]);
	zassert_equal(buf[6], 0x40, "frame control 1: %02x", buf[6]);
	zassert_ok(zwave_mac_decode(buf, sizeof(expected), ZWAVE_RADIO_RATE_R3, true, &d));
	zassert_true(d.routed && d.low_power);
	zassert_equal(d.header_type, ZWAVE_MAC_HDR_SINGLECAST);
	zassert_equal(d.beam_info, 0x4);
}

/** A multicast in channel configuration 3 has its control byte after the sequence number. */
ZTEST(zwave_mpdu, test_ch3_multicast)
{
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

	zassert_equal(buf[8], f.seq);
	zassert_equal(buf[9], ZWAVE_MAC_MCAST_MASK_SIZE, "multicast control %02x", buf[9]);
	zassert_ok(zwave_mac_decode(buf, len, ZWAVE_RADIO_RATE_R3, true, &d));
	zassert_true(zwave_mac_mcast_has(&d, 2));
	zassert_false(zwave_mac_mcast_has(&d, 1));
	zassert_mem_equal(d.payload, basic_set, sizeof(basic_set));
}

ZTEST_SUITE(zwave_mpdu, NULL, NULL, NULL, NULL, NULL);
