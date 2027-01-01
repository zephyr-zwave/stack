/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Test cases of 5011 that no other MAC test covers, one each, named after the case.
 *
 * B is the device under test. Radio C is the specification's frame generator and Zniffer: it
 * sends frames with single fields changed and records what B answers.
 */

#include <zephyr/kernel.h>

#include "mac_common.h"

/** Frame control octet, which has ACK Req, Low power and Header type (G.9959 Figure 8-11). */
#define FC0 5

#define FC0_ACK_REQ         0x40
#define FC0_ROUTED          0x80
#define FC0_HEADER_TYPE     0x0F
/** Header type of a routed singlecast in channel configuration 3 (G.9959 Table 8-14). */
#define CH3_HDR_TYPE_ROUTED 0x8
#define LAST_HEADER_TYPE    0x0F
#define FIRST_RESERVED_SRC  0xE9

/** Frames each of the two senders gets through in the contention cases. */
#define CONTENDED 8

/** What radio C sends next. */
static uint8_t gen_psdu[ZWAVE_RADIO_MAX_FRAME_SIZE];
static int gen_len;

/** A singlecast from C's side to B, asking for an ACK. */
static struct zwave_mac_frame to_b(void)
{
	static const uint8_t nop[] = {0x00};

	return (struct zwave_mac_frame){
		.home_id = HOME_ID,
		.src = NODE_NONE,
		.dst = NODE_B,
		.header_type = ZWAVE_MAC_HDR_SINGLECAST,
		.ch3 = c_ch3,
		.ack_req = true,
		.seq = SEQ,
		.payload = nop,
		.payload_len = sizeof(nop),
	};
}

static void encode(struct zwave_mac_frame f)
{
	gen_len = zwave_mac_encode(&f, c_ch3 ? ZWAVE_RADIO_RATE_R3 : ZWAVE_RADIO_RATE_R2, gen_psdu,
				   sizeof(gen_psdu));
	TEST_ASSERT(gen_len > 0, "zwave_mac_encode failed (err %d)", gen_len);
}

static void generate(void)
{
	int err = zwave_radio_tx(radio_c, c_ch3 ? 0 : EU_CH_R1_R2,
				 c_ch3 ? ZWAVE_RADIO_RATE_R3 : ZWAVE_RADIO_RATE_R2, gen_psdu,
				 gen_len, 0);

	TEST_ASSERT(err == 0 || err == -EBUSY, "zwave_radio_tx failed (err %d)", err);
}

/** Put a frame on the air and let the medium settle. */
static void inject(struct zwave_mac_frame f)
{
	encode(f);
	generate();
	k_sleep(SETTLE);
}

static void generate_fn(struct k_work *work)
{
	ARG_UNUSED(work);
	generate();
}

static K_WORK_DEFINE(generate_work, generate_fn);

/** 3.9: a multicast in channel configuration 3 reaches the node in its mask, unacknowledged. */
static void test_tc5011_3_09(void)
{
	uint8_t mask[ZWAVE_MAC_MCAST_MASK_SIZE] = {BIT(NODE_B - 1)};

	TEST_START("tc5011_3_09");
	before();
	use_ch3(ZWAVE_RADIO_REGION_JP);

	TEST_ASSERT(send_a((struct zwave_mac_tx){.mcast_mask = mask}) == 0, "multicast not sent");
	TEST_ASSERT(b_rx_len == 1 && b_rx[0].header_type == ZWAVE_MAC_HDR_MULTICAST,
		    "B got %zu frames", b_rx_len);
	TEST_ASSERT(c_log_len == 1, "multicast acknowledged");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_09");
}

/** Two send to B at once: A's frames get through, by retransmission if need be. */
static void contention(void)
{
	size_t from_a = 0;
	struct zwave_mac_frame f = to_b();

	for (int i = 0; i < CONTENDED; i++) {
		f.seq = 1 + i;
		encode(f);
		b_rx_len = 0;
		k_work_submit(&generate_work);
		TEST_ASSERT(send_a((struct zwave_mac_tx){
				    .dst = NODE_B, .ack_req = true, .seq = 1 + i}) == 0,
			    "frame %d of A lost", i);
		for (size_t n = 0; n < b_rx_len; n++) {
			from_a += b_rx[n].src == NODE_A;
		}
	}
	TEST_ASSERT(from_a >= CONTENDED, "B got %zu frames of A", from_a);
}

static void test_tc5011_3_12(void)
{
	TEST_START("tc5011_3_12");
	before();
	contention();
	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_12");
}

static void test_tc5011_3_13(void)
{
	TEST_START("tc5011_3_13");
	before();
	use_ch3(ZWAVE_RADIO_REGION_JP);
	contention();
	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_13");
}

/** 3.15: without ACK Req no ACK follows, in channel configuration 3. */
static void test_tc5011_3_15(void)
{
	struct zwave_mac_frame f;

	TEST_START("tc5011_3_15");
	before();
	use_ch3(ZWAVE_RADIO_REGION_JP);

	f = to_b();
	f.ack_req = false;
	inject(f);
	TEST_ASSERT(b_rx_len == 1, "B got %zu frames", b_rx_len);
	TEST_ASSERT(c_log_len == 0, "acknowledged without ACK Req");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_15");
}

/** 3.16 and 3.17: a multicast with ACK Req set is not acknowledged; its follow-up is. */
static void multicast_ack_req(void)
{
	static const uint8_t mask[ZWAVE_MAC_MCAST_MASK_SIZE] = {BIT(NODE_B - 1)};
	struct zwave_mac_frame f = to_b();

	f.header_type = ZWAVE_MAC_HDR_MULTICAST;
	f.mcast_mask = mask;
	f.mcast_mask_len = sizeof(mask);
	f.ack_req = false;
	encode(f);
	gen_psdu[FC0] |= FC0_ACK_REQ;
	generate();
	k_sleep(SETTLE);
	TEST_ASSERT(c_log_len == 0, "multicast acknowledged");

	inject(to_b());
	TEST_ASSERT(c_log_len == 1 && c_log[0].f.header_type == ZWAVE_MAC_HDR_ACK,
		    "follow-up not acknowledged");
}

static void test_tc5011_3_16(void)
{
	TEST_START("tc5011_3_16");
	before();
	multicast_ack_req();
	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_16");
}

static void test_tc5011_3_17(void)
{
	TEST_START("tc5011_3_17");
	before();
	use_ch3(ZWAVE_RADIO_REGION_JP);
	multicast_ack_req();
	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_17");
}

/**
 * A singlecast and a multicast with a wrong FCS reach nothing and get no ACK, however often; a
 * good frame then does both.
 */
static void bad_fcs(void)
{
	static const uint8_t mask[ZWAVE_MAC_MCAST_MASK_SIZE] = {BIT(NODE_B - 1)};
	struct zwave_mac_frame multicast = to_b();

	multicast.header_type = ZWAVE_MAC_HDR_MULTICAST;
	multicast.mcast_mask = mask;
	multicast.mcast_mask_len = sizeof(mask);
	multicast.ack_req = false;

	encode(to_b());
	for (int i = 0; i < 3; i++) {
		zwave_radio_remote_corrupt_fcs(radio_c);
		generate();
		k_sleep(SETTLE);
	}
	encode(multicast);
	zwave_radio_remote_corrupt_fcs(radio_c);
	generate();
	k_sleep(SETTLE);
	TEST_ASSERT(c_log_len == 0, "%zu frames from B", c_log_len);
	TEST_ASSERT(b_rx_len == 0, "B got %zu frames", b_rx_len);

	inject(to_b());
	TEST_ASSERT(c_log_len == 1 && c_log[0].f.header_type == ZWAVE_MAC_HDR_ACK,
		    "not acknowledged");
	TEST_ASSERT(b_rx_len == 1, "B got %zu frames", b_rx_len);
}

/** 3.21: an 8-bit FCS that is wrong. */
static void test_tc5011_3_21(void)
{
	TEST_START("tc5011_3_21");
	before();
	bad_fcs();
	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_21");
}

/** 3.22: an ACK with a wrong CRC is no ACK, so the frame is sent again. */
static void test_tc5011_3_22(void)
{
	static const uint8_t nop[] = {0x00};

	TEST_START("tc5011_3_22");
	before();
	use_ch3(ZWAVE_RADIO_REGION_JP);
	c_mode = C_ACK_BAD_FCS;
	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_NONE,
						 .ack_req = true,
						 .payload = nop,
						 .payload_len = sizeof(nop)}) != 0,
		    "taken as acknowledged");
	TEST_ASSERT(c_log_len == 3, "%zu transmissions", c_log_len);
	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_22");
}

static void test_tc5011_3_46(void)
{
	TEST_START("tc5011_3_46");
	before();
	bad_fcs();
	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_46");
}

/** 3.47: a 16-bit CRC that is wrong. */
static void test_tc5011_3_47(void)
{
	TEST_START("tc5011_3_47");
	before();
	use_ch3(ZWAVE_RADIO_REGION_JP);
	bad_fcs();
	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_47");
}

/** 3.25: neither a singlecast nor a multicast of another HomeID is answered or taken. */
static void test_tc5011_3_25(void)
{
	static const uint8_t mask[ZWAVE_MAC_MCAST_MASK_SIZE] = {BIT(NODE_B - 1)};
	struct zwave_mac_frame f;

	TEST_START("tc5011_3_25");
	before();

	f = to_b();
	f.home_id = OTHER_HOME_ID;
	inject(f);
	f.header_type = ZWAVE_MAC_HDR_MULTICAST;
	f.mcast_mask = mask;
	f.mcast_mask_len = sizeof(mask);
	f.ack_req = false;
	inject(f);
	TEST_ASSERT(b_rx_len == 0, "B took %zu frames of another domain", b_rx_len);
	TEST_ASSERT(c_log_len == 0, "another domain answered");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_25");
}

/** 3.26: the ACK goes to whatever Source NodeID a frame has, reserved ones included. */
static void test_tc5011_3_26(void)
{
	static const uint8_t sources[] = {7, ZWAVE_NODE_ID_UNINIT, FIRST_RESERVED_SRC,
					  ZWAVE_NODE_ID_BROADCAST};
	struct zwave_mac_frame f;

	TEST_START("tc5011_3_26");
	before();

	ARRAY_FOR_EACH(sources, i) {
		c_log_len = 0;
		f = to_b();
		f.src = sources[i];
		inject(f);
		TEST_ASSERT(c_log_len == 1 && c_log[0].f.dst == sources[i],
			    "source 0x%02x not answered", sources[i]);
	}

	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_26");
}

/** 3.29: the ACK to a low power frame has Low power set in channel configuration 3 too. */
static void test_tc5011_3_29(void)
{
	static const uint8_t mask[ZWAVE_MAC_MCAST_MASK_SIZE] = {BIT(NODE_B - 1)};

	TEST_START("tc5011_3_29");
	before();
	use_ch3(ZWAVE_RADIO_REGION_JP);

	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_B, .ack_req = true}) == 0,
		    "not acknowledged");
	TEST_ASSERT(!c_log[0].f.low_power && !c_log[1].f.low_power, "low power by default");
	c_log_len = 0;
	TEST_ASSERT(send_a((struct zwave_mac_tx){
			    .dst = NODE_B, .ack_req = true, .low_power = true}) == 0,
		    "low power frame not acknowledged");
	TEST_ASSERT(c_log_len == 2 && c_log[1].f.low_power, "ACK without Low power");
	c_log_len = 0;
	TEST_ASSERT(send_a((struct zwave_mac_tx){.mcast_mask = mask, .low_power = true}) == 0,
		    "multicast not sent");
	TEST_ASSERT(c_log_len == 1, "multicast acknowledged");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_29");
}

/** 3.30: a frame with Speed modified set is taken; no frame of the MAC has it set itself. */
static void test_tc5011_3_30(void)
{
	static const uint8_t mask[ZWAVE_MAC_MCAST_MASK_SIZE] = {BIT(NODE_B - 1)};
	struct zwave_mac_frame f;

	TEST_START("tc5011_3_30");
	before();

	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_B, .ack_req = true}) == 0,
		    "not acknowledged");
	TEST_ASSERT(send_a((struct zwave_mac_tx){.mcast_mask = mask}) == 0, "multicast not sent");
	for (size_t i = 0; i < c_log_len; i++) {
		TEST_ASSERT(!c_log[i].f.speed_modified, "frame %zu has Speed modified", i);
	}

	c_log_len = 0;
	b_rx_len = 0;
	f = to_b();
	f.speed_modified = true;
	inject(f);
	TEST_ASSERT(b_rx_len == 1 && c_log_len == 1, "Speed modified frame not taken");
	TEST_ASSERT(!c_log[0].f.speed_modified, "ACK has Speed modified");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_30");
}

/** 3.31 and 3.32: no header type but singlecast is answered, to B or to 0xFF. */
static void header_types(void)
{
	static const uint8_t to[] = {NODE_B, ZWAVE_NODE_ID_BROADCAST};

	ARRAY_FOR_EACH(to, i) {
		for (int type = ZWAVE_MAC_HDR_MULTICAST; type <= LAST_HEADER_TYPE; type++) {
			struct zwave_mac_frame f = to_b();

			if (c_ch3 && type == CH3_HDR_TYPE_ROUTED) {
				/* A routed singlecast there, which is acknowledged. */
				continue;
			}
			f.dst = to[i];
			encode(f);
			gen_psdu[FC0] = (gen_psdu[FC0] & ~FC0_HEADER_TYPE) | type;
			c_log_len = 0;
			generate();
			k_sleep(SETTLE);
			TEST_ASSERT(c_log_len == 0, "header type %d to %u answered", type, to[i]);
		}
	}
}

static void test_tc5011_3_31(void)
{
	TEST_START("tc5011_3_31");
	before();
	header_types();
	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_31");
}

static void test_tc5011_3_32(void)
{
	TEST_START("tc5011_3_32");
	before();
	use_ch3(ZWAVE_RADIO_REGION_JP);
	header_types();
	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_32");
}

/** 3.33: a multicast with another header type is not answered. */
static void test_tc5011_3_33(void)
{
	static const uint8_t mask[ZWAVE_MAC_MCAST_MASK_SIZE] = {BIT(NODE_B - 1)};
	struct zwave_mac_frame f;

	TEST_START("tc5011_3_33");
	before();

	f = to_b();
	f.header_type = ZWAVE_MAC_HDR_MULTICAST;
	f.mcast_mask = mask;
	f.mcast_mask_len = sizeof(mask);
	f.ack_req = false;
	for (int type = ZWAVE_MAC_HDR_SINGLECAST; type <= LAST_HEADER_TYPE; type++) {
		if (type == ZWAVE_MAC_HDR_MULTICAST) {
			continue;
		}
		encode(f);
		gen_psdu[FC0] = (gen_psdu[FC0] & ~FC0_HEADER_TYPE) | type;
		generate();
		k_sleep(SETTLE);
		TEST_ASSERT(c_log_len == 0, "header type %d answered", type);
	}

	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_33");
}

/** 3.35: of the routed frames, only one of header type singlecast may be acknowledged. */
static void test_tc5011_3_35(void)
{
	static const uint8_t to[] = {NODE_B, ZWAVE_NODE_ID_BROADCAST};

	TEST_START("tc5011_3_35");
	before();

	ARRAY_FOR_EACH(to, i) {
		for (int type = ZWAVE_MAC_HDR_MULTICAST; type <= LAST_HEADER_TYPE; type++) {
			struct zwave_mac_frame f = to_b();

			f.dst = to[i];
			encode(f);
			gen_psdu[FC0] = FC0_ROUTED | FC0_ACK_REQ | type;
			c_log_len = 0;
			generate();
			k_sleep(SETTLE);
			TEST_ASSERT(c_log_len == 0, "routed type %d to %u answered", type, to[i]);
		}
	}

	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_35");
}

/** 3.52: an ACK of another header type does not acknowledge. */
static void test_tc5011_3_52(void)
{
	TEST_START("tc5011_3_52");
	before();

	c_mode = C_ACK_TYPE;
	for (c_ack_type = ZWAVE_MAC_HDR_SINGLECAST; c_ack_type <= LAST_HEADER_TYPE; c_ack_type++) {
		if (c_ack_type == ZWAVE_MAC_HDR_ACK) {
			continue;
		}
		c_log_len = 0;
		TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_NONE, .ack_req = true}) ==
				    -ETIMEDOUT,
			    "header type %d taken for an ACK", c_ack_type);
	}

	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_52");
}

/** 3.53 and 3.54: every frame is acknowledged with its own sequence number, repeated or not. */
static void repeated_seq(uint8_t seq)
{
	struct zwave_mac_frame f = to_b();

	f.seq = seq;
	c_log_len = 0;
	inject(f);
	inject(f);
	TEST_ASSERT(c_log_len == 2 && c_log[0].f.seq == seq && c_log[1].f.seq == seq,
		    "sequence number %u not echoed", seq);
}

static void test_tc5011_3_53(void)
{
	TEST_START("tc5011_3_53");
	before();
	repeated_seq(SEQ);
	repeated_seq(0);
	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_53");
}

static void test_tc5011_3_54(void)
{
	TEST_START("tc5011_3_54");
	before();
	use_ch3(ZWAVE_RADIO_REGION_JP);
	repeated_seq(0xA5);
	c_mode = C_ACK_WRONG_SEQ;
	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_NONE, .ack_req = true}) == -ETIMEDOUT,
		    "ACK with another sequence number taken");
	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_54");
}

/** 3.59 and 3.60: broadcast and reserved destinations are not acknowledged, reserved not taken. */
static void reserved_destinations(void)
{
	static const uint8_t to[] = {FIRST_RESERVED_SRC, 0xFE, ZWAVE_NODE_ID_BROADCAST};

	ARRAY_FOR_EACH(to, i) {
		struct zwave_mac_frame f = to_b();

		f.dst = to[i];
		b_rx_len = 0;
		inject(f);
		TEST_ASSERT(c_log_len == 0, "destination 0x%02x acknowledged", to[i]);
		TEST_ASSERT(b_rx_len == (to[i] == ZWAVE_NODE_ID_BROADCAST ? 1 : 0),
			    "destination 0x%02x: %zu frames", to[i], b_rx_len);
	}
}

static void test_tc5011_3_59(void)
{
	TEST_START("tc5011_3_59");
	before();
	reserved_destinations();
	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_59");
}

static void test_tc5011_3_60(void)
{
	TEST_START("tc5011_3_60");
	before();
	use_ch3(ZWAVE_RADIO_REGION_JP);
	reserved_destinations();
	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_60");
}

#define TC(n) {.test_id = "tc5011_" #n, .test_main_f = test_tc5011_##n}

static const struct bst_test_instance test_tc5011[] = {
	TC(3_09), TC(3_12), TC(3_13), TC(3_15), TC(3_16), TC(3_17), TC(3_21), TC(3_22),
	TC(3_46), TC(3_47), TC(3_25), TC(3_26), TC(3_29), TC(3_30), TC(3_31), TC(3_32),
	TC(3_33), TC(3_35), TC(3_52), TC(3_53), TC(3_54), TC(3_59), TC(3_60), BSTEST_END_MARKER,
};

struct bst_test_list *test_tc5011_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, test_tc5011);
}
