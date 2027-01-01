/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Tests of the Long Range frame format.
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include "zwave_test.h"
#include <zephyr/zwave/mac.h>
#include "zwave_radio_remote.h"

#include "lr_common.h"

/** First byte of the payload in an MPDU. */
#define OFF_PAYLOAD 12

/** Byte of the MPDU with the frame control field. */
#define OFF_FC 8

/** The frame of the codec tests. */
static const struct zwave_mac_frame codec_frame = {
	.home_id = HOME_ID,
	.src = NODE_B,
	.dst = 0xFA5,
	.header_type = ZWAVE_MAC_HDR_SINGLECAST,
	.ack_req = true,
	.seq = SEQ,
	.noise_dbm = -95,
	.tx_power_dbm = 14,
	.payload = nop,
	.payload_len = sizeof(nop),
};

/** 5007 3.12: where each field of a singlecast is (5009 clause 6.3.1), and back. */
static void test_lr_mpdu_singlecast(void)
{
	int err;
	TEST_START("lr_mpdu_singlecast");

	static const uint8_t expected[] = {0xC0, 0xFF, 0xEE, 0x01, 0x12, 0x3F, 0xA5,
					   15,   0x81, SEQ,  0xA1, 14,   0x00};
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	struct zwave_mac_frame f;

	TEST_ASSERT(zwave_mac_encode(&codec_frame, ZWAVE_RADIO_RATE_LR1, buf, sizeof(buf)) ==
			    sizeof(expected),
		    "zwave_mac_encode(...) is not sizeof(expected)");
	TEST_ASSERT(memcmp(buf, expected, sizeof(expected)) == 0, "buf differs from expected");
	err = zwave_mac_decode(buf, sizeof(expected), ZWAVE_RADIO_RATE_LR1, false, &f);
	TEST_ASSERT(err == 0, "zwave_mac_decode failed (err %d)", err);
	TEST_ASSERT(f.home_id == HOME_ID, "f.home_id is %lld, not HOME_ID", (long long)(f.home_id));
	TEST_ASSERT(f.src == NODE_B, "f.src is %lld, not NODE_B", (long long)(f.src));
	TEST_ASSERT(f.dst == 0xFA5, "f.dst is %lld, not 0xFA5", (long long)(f.dst));
	TEST_ASSERT(f.header_type == ZWAVE_MAC_HDR_SINGLECAST,
		    "f.header_type is %lld, not ZWAVE_MAC_HDR_SINGLECAST",
		    (long long)(f.header_type));
	TEST_ASSERT(f.ack_req, "f.ack_req is false");
	TEST_ASSERT(f.seq == SEQ, "f.seq is %lld, not SEQ", (long long)(f.seq));
	TEST_ASSERT(f.noise_dbm == -95, "f.noise_dbm is %lld, not -95", (long long)(f.noise_dbm));
	TEST_ASSERT(f.tx_power_dbm == 14, "f.tx_power_dbm is %lld, not 14",
		    (long long)(f.tx_power_dbm));
	TEST_ASSERT(f.payload_len == sizeof(nop), "f.payload_len is %lld, not sizeof(nop)",
		    (long long)(f.payload_len));

	ZWAVE_TEST_PASS_AND_EXIT("lr_mpdu_singlecast");
}

/** 5007 3.22 and 3.23: the ACK has the signal strength after the common fields. */
static void test_lr_mpdu_ack(void)
{
	int err;
	TEST_START("lr_mpdu_ack");

	struct zwave_mac_frame f = codec_frame;
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];

	f.header_type = ZWAVE_MAC_HDR_ACK;
	f.ack_req = false;
	f.acked_rssi_dbm = -70;
	f.payload_len = 0;
	TEST_ASSERT(zwave_mac_encode(&f, ZWAVE_RADIO_RATE_LR1, buf, sizeof(buf)) == OFF_PAYLOAD + 1,
		    "zwave_mac_encode(&f, ZWAVE_RADIO_RATE_LR1, buf, sizeof(buf)) is not "
		    "OFF_PAYLOAD + 1");
	TEST_ASSERT(buf[OFF_FC] == ZWAVE_MAC_HDR_ACK, "buf[OFF_FC] is %lld, not ZWAVE_MAC_HDR_ACK",
		    (long long)(buf[OFF_FC]));
	TEST_ASSERT((int8_t)buf[OFF_PAYLOAD] == -70, "(int8_t)buf[OFF_PAYLOAD] is not -70");
	err = zwave_mac_decode(buf, OFF_PAYLOAD + 1, ZWAVE_RADIO_RATE_LR1, false, &f);
	TEST_ASSERT(err == 0, "zwave_mac_decode failed (err %d)", err);
	TEST_ASSERT(f.acked_rssi_dbm == -70, "f.acked_rssi_dbm is %lld, not -70",
		    (long long)(f.acked_rssi_dbm));
	TEST_ASSERT(f.payload_len == 0, "f.payload_len is %lld, not 0", (long long)(f.payload_len));
	/* Without it. */
	buf[OFF_LEN]--;
	err = zwave_mac_decode(buf, OFF_PAYLOAD, ZWAVE_RADIO_RATE_LR1, false, &f);
	TEST_ASSERT(err == -EBADMSG, "zwave_mac_decode returned %d, not -EBADMSG", err);

	ZWAVE_TEST_PASS_AND_EXIT("lr_mpdu_ack");
}

/** 5007 3.25: an unknown header extension is skipped, or its frame discarded if it says so. */
static void test_lr_mpdu_extension(void)
{
	int err;
	TEST_START("lr_mpdu_extension");

	uint8_t buf[] = {0xC0, 0xFF, 0xEE, 0x01, 0x12, 0x3F, 0xA5, 18,
			 0xC1, SEQ,  0xA1, 14,   0x52, 0xAA, 0xBB, 0x20};
	struct zwave_mac_frame f;

	err = zwave_mac_decode(buf, sizeof(buf), ZWAVE_RADIO_RATE_LR1, false, &f);
	TEST_ASSERT(err == 0, "zwave_mac_decode failed (err %d)", err);
	TEST_ASSERT(f.payload_len == 1, "f.payload_len is %lld, not 1", (long long)(f.payload_len));
	TEST_ASSERT(f.payload[0] == 0x20, "f.payload[0] is %lld, not 0x20",
		    (long long)(f.payload[0]));
	buf[OFF_PAYLOAD] |= BIT(3);
	err = zwave_mac_decode(buf, sizeof(buf), ZWAVE_RADIO_RATE_LR1, false, &f);
	TEST_ASSERT(err == -EBADMSG, "zwave_mac_decode returned %d, not -EBADMSG", err);
	/* Longer than the frame. */
	buf[OFF_PAYLOAD] = 0x57;
	err = zwave_mac_decode(buf, sizeof(buf), ZWAVE_RADIO_RATE_LR1, false, &f);
	TEST_ASSERT(err == -EBADMSG, "zwave_mac_decode returned %d, not -EBADMSG", err);

	ZWAVE_TEST_PASS_AND_EXIT("lr_mpdu_extension");
}

/** 5007 3.30: reserved header types are discarded, and reserved bits ignored. */
static void test_lr_mpdu_header_type(void)
{
	TEST_START("lr_mpdu_header_type");

	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	const int len = zwave_mac_encode(&codec_frame, ZWAVE_RADIO_RATE_LR1, buf, sizeof(buf));
	struct zwave_mac_frame f;

	for (uint8_t type = 0; type < BIT(3); type++) {
		const bool ok = type == ZWAVE_MAC_HDR_SINGLECAST || type == ZWAVE_MAC_HDR_ACK;

		buf[OFF_FC] = BIT(7) | GENMASK(5, 3) | type;
		TEST_ASSERT(zwave_mac_decode(buf, len, ZWAVE_RADIO_RATE_LR1, false, &f) ==
				    (ok ? 0 : -EBADMSG),
			    "type %u", type);
	}

	ZWAVE_TEST_PASS_AND_EXIT("lr_mpdu_header_type");
}

/** The longest frame is of 190 bytes, FCS included (5009 Tables 5.27 and 6.32). */
static void test_lr_mpdu_max_length(void)
{
	int err;
	TEST_START("lr_mpdu_max_length");

	static const uint8_t payload[ZWAVE_RADIO_MAX_FRAME_SIZE];
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	struct zwave_mac_frame f = codec_frame;
	const int max = ZWAVE_RADIO_MAX_FRAME_SIZE_LR1 - ZWAVE_RADIO_FCS_SIZE_R3;

	f.payload = payload;
	f.payload_len = max - OFF_PAYLOAD;
	TEST_ASSERT(zwave_mac_encode(&f, ZWAVE_RADIO_RATE_LR1, buf, sizeof(buf)) == max,
		    "zwave_mac_encode(&f, ZWAVE_RADIO_RATE_LR1, buf, sizeof(buf)) is not max");
	TEST_ASSERT(buf[OFF_LEN] == ZWAVE_RADIO_MAX_FRAME_SIZE_LR1,
		    "buf[OFF_LEN] is %lld, not ZWAVE_RADIO_MAX_FRAME_SIZE_LR1",
		    (long long)(buf[OFF_LEN]));
	err = zwave_mac_decode(buf, max, ZWAVE_RADIO_RATE_LR1, false, &f);
	TEST_ASSERT(err == 0, "zwave_mac_decode failed (err %d)", err);
	err = zwave_mac_decode(buf, max - 1, ZWAVE_RADIO_RATE_LR1, false, &f);
	TEST_ASSERT(err == -EBADMSG, "zwave_mac_decode returned %d, not -EBADMSG", err);
	f.payload_len++;
	err = zwave_mac_encode(&f, ZWAVE_RADIO_RATE_LR1, buf, sizeof(buf));
	TEST_ASSERT(err == -EMSGSIZE, "zwave_mac_encode returned %d, not -EMSGSIZE", err);

	ZWAVE_TEST_PASS_AND_EXIT("lr_mpdu_max_length");
}

static const struct bst_test_instance lr_mpdu_tests[] = {
	{.test_id = "lr_mpdu_singlecast", .test_main_f = test_lr_mpdu_singlecast},
	{.test_id = "lr_mpdu_ack", .test_main_f = test_lr_mpdu_ack},
	{.test_id = "lr_mpdu_extension", .test_main_f = test_lr_mpdu_extension},
	{.test_id = "lr_mpdu_header_type", .test_main_f = test_lr_mpdu_header_type},
	{.test_id = "lr_mpdu_max_length", .test_main_f = test_lr_mpdu_max_length},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_lr_mpdu_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, lr_mpdu_tests);
}
