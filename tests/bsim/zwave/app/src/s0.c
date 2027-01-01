/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Security 0 tests after 5046 clause 4.2.5 and SDS10865, on a door lock.
 */

#include "harness.h"

/** Length of a nonce and of the MAC. */
#define S0_LEN    8
/** Sequencing octet flag: the command takes two frames. */
#define SEQUENCED 0x10
/** Sequencing octet flag: the second of them. */
#define SECOND    0x20
/** Most command octets of a frame from the controller. */
#define PART      28
/** Longest frame that needs no Transport Service. */
#define FRAME_MAX 46
/** Later than any S0 bootstrapping step may take. */
#define TOO_LATE  K_SECONDS(11)

static const struct zwave_app_info info = {
	.manufacturer_id = 0x1234,
	.product_type_id = 0x0001,
	.product_id = 0x0002,
	.generic = 0x40,
	.specific = 0x01,
	.role_type = ZWAVE_PLUS_ROLE_END_NODE_ALWAYS_ON,
	.hw_version = 1,
};

/** Lock state set by the stack, or -1. */
static int lock_cb_state;

static void on_lock(bool locked)
{
	lock_cb_state = locked;
}

static const struct zwave_app_cb cb = {.lock_set = on_lock};

/** The temporary key of S0 bootstrapping. */
static const uint8_t zero_key[S2_KEY_LEN];

/** The nonce the controller gives out. */
static const uint8_t ctl_nonce[S0_LEN] = {0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8};

/** The controller's own implementation of OFB, one block at a time. */
static void s0_ofb(const uint8_t *net, const uint8_t *iv, uint8_t *data, size_t len)
{
	int err;
	uint8_t fill[S2_KEY_LEN], key[S2_KEY_LEN], in[S2_KEY_LEN], out[S2_KEY_LEN];

	memset(fill, 0xAA, sizeof(fill));
	err = s2_aes(net, fill, key);
	TEST_ASSERT(err == 0, "s2_aes failed (err %d)", err);
	memcpy(in, iv, sizeof(in));
	for (size_t i = 0; i < len; i += S2_KEY_LEN) {
		err = s2_aes(key, in, out);
		TEST_ASSERT(err == 0, "s2_aes failed (err %d)", err);
		for (size_t j = 0; j < MIN(len - i, S2_KEY_LEN); j++) {
			data[i + j] ^= out[j];
		}
		memcpy(in, out, sizeof(in));
	}
}

/** The controller's MAC: CBC-MAC of the message laid out with its padding. */
static void s0_mac(const uint8_t *net, const uint8_t *iv, uint8_t cmd, uint8_t src, uint8_t dst,
		   const uint8_t *enc, uint8_t len, uint8_t *mac)
{
	int err;
	uint8_t msg[128] = {0};
	uint8_t fill[S2_KEY_LEN], key[S2_KEY_LEN], in[S2_KEY_LEN], state[S2_KEY_LEN] = {0};

	memset(fill, 0x55, sizeof(fill));
	err = s2_aes(net, fill, key);
	TEST_ASSERT(err == 0, "s2_aes failed (err %d)", err);
	memcpy(msg, iv, S2_KEY_LEN);
	msg[16] = cmd;
	msg[17] = src;
	msg[18] = dst;
	msg[19] = len;
	memcpy(&msg[20], enc, len);
	for (size_t i = 0; i < 20 + len; i += S2_KEY_LEN) {
		for (size_t j = 0; j < S2_KEY_LEN; j++) {
			in[j] = state[j] ^ msg[i + j];
		}
		err = s2_aes(key, in, state);
		TEST_ASSERT(err == 0, "s2_aes failed (err %d)", err);
	}
	memcpy(mac, state, S0_LEN);
}

/** The last nonce the node gave the controller. */
static uint8_t dut_nonce[S0_LEN];

/** Take the node's Nonce Report from the controller's log. */
static bool take_nonce(void)
{
	const struct logged *l = find(&ctl, (const uint8_t[]){0x98, 0x80}, 2);

	if (l != NULL) {
		TEST_ASSERT(l->len == 2 + S0_LEN, "l->len is %lld, not 2 + S0_LEN",
			    (long long)(l->len));
		memcpy(dut_nonce, &l->data[2], S0_LEN);
	}

	return l != NULL;
}

/** Last frame built, to replay it. */
static uint8_t last[64];
static uint8_t last_len;

/** Build the frame for one part of a command, with the node's nonce. */
static void build(const uint8_t *net, uint8_t cmd, uint8_t seq, const uint8_t *data, uint8_t len)
{
	static uint8_t count;
	uint8_t iv[S2_KEY_LEN];

	memset(iv, ++count, S0_LEN);
	memcpy(&iv[S0_LEN], dut_nonce, S0_LEN);
	last[0] = 0x98;
	last[1] = cmd;
	memcpy(&last[2], iv, S0_LEN);
	last[10] = seq;
	memcpy(&last[11], data, len);
	s0_ofb(net, iv, &last[10], 1 + len);
	last[11 + len] = dut_nonce[0];
	s0_mac(net, iv, cmd, CTL, DUT, &last[10], 1 + len, &last[12 + len]);
	last_len = 12 + len + S0_LEN;
}

/** Send a command that fits one frame. */
static void s0_send(const uint8_t *net, const uint8_t *data, uint8_t len)
{
	CTL_SEND(0x98, 0x40);
	TEST_ASSERT(take_nonce(), "no Nonce Report");
	build(net, 0x81, 0, data, len);
	send_from(&ctl, DUT, last, last_len);
}

#define S0_SEND(net, ...)                                                                          \
	do {                                                                                       \
		const uint8_t s0_[] = {__VA_ARGS__};                                               \
		s0_send(net, s0_, sizeof(s0_));                                                    \
	} while (0)

/**
 * @brief Give the node the nonces it asks for and decrypt what it sends.
 *
 * @param net Network key.
 * @param out The command.
 * @return Its length.
 */
static size_t s0_receive(const uint8_t *net, uint8_t *out)
{
	uint8_t rsp[2 + S0_LEN] = {0x98, 0x80};
	size_t n = 0;

	memcpy(&rsp[2], ctl_nonce, S0_LEN);
	EXPECT(&ctl, 0x98, 0x40);
	for (bool more = true; more;) {
		const struct logged *l;
		uint8_t iv[S2_KEY_LEN], mac[S0_LEN], part[ZWAVE_RADIO_MAX_FRAME_SIZE];
		uint8_t len;

		send_from(&ctl, DUT, rsp, sizeof(rsp));
		l = find(&ctl, (const uint8_t[]){0x98, 0xC1}, 2);
		more = l != NULL;
		if (l == NULL) {
			l = find(&ctl, (const uint8_t[]){0x98, 0x81}, 2);
		}
		TEST_ASSERT(l != NULL, "no S0 frame");
		TEST_ASSERT(l->len <= FRAME_MAX, "l->len is %lld, above FRAME_MAX",
			    (long long)(l->len));
		len = l->len - 19;
		memcpy(iv, &l->data[2], S0_LEN);
		memcpy(&iv[S0_LEN], ctl_nonce, S0_LEN);
		TEST_ASSERT(l->data[10 + len] == ctl_nonce[0],
			    "l->data[10 + len] is %lld, not ctl_nonce[0]",
			    (long long)(l->data[10 + len]));
		s0_mac(net, iv, l->data[1], DUT, CTL, &l->data[10], len, mac);
		TEST_ASSERT(memcmp(mac, &l->data[11 + len], S0_LEN) == 0, "not authentic");
		memcpy(part, &l->data[10], len);
		s0_ofb(net, iv, part, len);
		TEST_ASSERT((part[0] & 0xF0) ==
				    (more ? SEQUENCED : (n > 0 ? SEQUENCED | SECOND : 0)),
			    "(part[0] & 0xF0) is not (more ? SEQUENCED : (n > 0 ? SEQUENCED | "
			    "SECOND : 0))");
		memcpy(&out[n], &part[1], len - 1);
		n += len - 1;
	}

	return n;
}

#define S0_EXPECT(net, ...)                                                                        \
	do {                                                                                       \
		const uint8_t exp_[] = {__VA_ARGS__};                                              \
		uint8_t pt_[ZWAVE_RADIO_MAX_FRAME_SIZE];                                           \
		TEST_ASSERT(s0_receive(net, pt_) == sizeof(exp_),                                  \
			    "s0_receive(net, pt_) is not sizeof(exp_)");                           \
		TEST_ASSERT(memcmp(pt_, exp_, sizeof(exp_)) == 0, "pt_ differs from exp_");        \
	} while (0)

/** Start the node as if S0 bootstrapping had succeeded. */
static void grant(void)
{
	int err;
	struct zwave_s0_stored *s = zwave_s0_stored();

	s->granted = 1;
	memcpy(s->key, net_key, S2_KEY_LEN);
	err = zwave_app_start(HOME_ID, DUT);
	TEST_ASSERT(err == 0, "zwave_app_start failed (err %d)", err);
}

static void before(void)
{
	harness_start(&info, &cb);
	zwave_app_lock_update(true);
	k_sleep(SETTLE);
	lock_cb_state = -1;
}

/** S0 bootstrapping, then the lock works with S0; S2 can no longer start. */
static void test_s0_bootstrapping(void)
{
	int err;
	TEST_START("s0_bootstrapping");
	before();

	uint8_t set[2 + S2_KEY_LEN] = {0x98, 0x06};

	memcpy(&set[2], net_key, S2_KEY_LEN);
	zwave_s0_included();
	zwave_s2_included();
	CTL_SEND(0x98, 0x04, 0x00);
	EXPECT(&ctl, 0x98, 0x05, 0x00);
	CTL_SEND(0x9F, 0x04);
	EXPECT_NONE(&ctl, 0x9F);

	/* The temporary key is good for nothing but the network key. */
	S0_SEND(zero_key, 0x62, 0x01, 0x00);
	TEST_ASSERT(lock_cb_state == -1, "lock_cb_state is %lld, not -1",
		    (long long)(lock_cb_state));
	TEST_ASSERT(!zwave_s0_granted(), "zwave_s0_granted is true");

	s0_send(zero_key, set, sizeof(set));
	S0_EXPECT(net_key, 0x98, 0x07);
	TEST_ASSERT(zwave_s0_granted(), "zwave_s0_granted() is false");

	S0_SEND(net_key, 0x62, 0x01, 0x00);
	TEST_ASSERT(lock_cb_state == 0, "lock_cb_state is %lld, not 0", (long long)(lock_cb_state));
	S0_SEND(net_key, 0x62, 0x02);
	S0_EXPECT(net_key, 0x62, 0x03, 0x00, 0x00, 0x02, 0xFE, 0xFE, 0x00, 0x00);

	/* The key set again with the known key, and a second Scheme Get: ignored. */
	S0_SEND(net_key, 0x98, 0x06, 0x00);
	CTL_SEND(0x98, 0x04, 0x00);
	EXPECT_NONE(&ctl, 0x98, 0x05);

	/* It is stored, and gone after a reset. */
	memset(zwave_s0_stored(), 0, sizeof(struct zwave_s0_stored));
	err = settings_load_subtree("zwave");
	TEST_ASSERT(err == 0, "settings_load_subtree failed (err %d)", err);
	TEST_ASSERT(zwave_s0_granted(), "zwave_s0_granted() is false");
	TEST_ASSERT(memcmp(zwave_s0_stored()->key, net_key, S2_KEY_LEN) == 0,
		    "zwave_s0_stored()->key differs from net_key");
	err = zwave_app_reset_locally();
	TEST_ASSERT(err == 0, "zwave_app_reset_locally failed (err %d)", err);
	TEST_ASSERT(!zwave_s0_granted(), "zwave_s0_granted is true");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s0_bootstrapping");
}

/** Bootstrapping only starts just after inclusion, and not after S2 bootstrapping began. */
static void test_s0_bootstrapping_refused(void)
{
	TEST_START("s0_bootstrapping_refused");
	before();

	CTL_SEND(0x98, 0x04, 0x00);
	EXPECT_NONE(&ctl, 0x98);
	CTL_SEND(0x98, 0x40);
	EXPECT_NONE(&ctl, 0x98);

	zwave_s0_included();
	k_sleep(TOO_LATE);
	CTL_SEND(0x98, 0x04, 0x00);
	EXPECT_NONE(&ctl, 0x98);

	/* The controller starts S2 bootstrapping and cancels it. */
	zwave_s0_included();
	zwave_s2_included();
	CTL_SEND(0x9F, 0x04);
	CTL_SEND(0x9F, 0x07, 0x06);
	CTL_SEND(0x98, 0x04, 0x00);
	EXPECT_NONE(&ctl, 0x98);

	/* No Network Key Set in time. */
	zwave_s0_included();
	CTL_SEND(0x98, 0x04, 0x00);
	EXPECT(&ctl, 0x98, 0x05, 0x00);
	k_sleep(TOO_LATE);
	CTL_SEND(0x98, 0x40);
	EXPECT_NONE(&ctl, 0x98);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s0_bootstrapping_refused");
}

/** Replays, wrong MACs and late frames are dropped; each uses the nonce up. */
static void test_s0_authenticity(void)
{
	TEST_START("s0_authenticity");
	before();

	const uint8_t unlock[] = {0x62, 0x01, 0x00};

	grant();
	s0_send(net_key, unlock, sizeof(unlock));
	TEST_ASSERT(lock_cb_state == 0, "lock_cb_state is %lld, not 0", (long long)(lock_cb_state));
	lock_cb_state = -1;
	send_from(&ctl, DUT, last, last_len);
	TEST_ASSERT(lock_cb_state == -1, "replayed");

	CTL_SEND(0x98, 0x40);
	TEST_ASSERT(take_nonce(), "take_nonce() is false");
	build(net_key, 0x81, 0, unlock, sizeof(unlock));
	last[last_len - 1] ^= 1;
	send_from(&ctl, DUT, last, last_len);
	last[last_len - 1] ^= 1;
	send_from(&ctl, DUT, last, last_len);
	TEST_ASSERT(lock_cb_state == -1, "nonce used after a wrong MAC");

	CTL_SEND(0x98, 0x40);
	TEST_ASSERT(take_nonce(), "take_nonce() is false");
	build(net_key, 0x81, 0, unlock, sizeof(unlock));
	k_sleep(TOO_LATE);
	send_from(&ctl, DUT, last, last_len);
	TEST_ASSERT(lock_cb_state == -1, "nonce used too late");

	/* Another node cannot use the controller's nonce. */
	CTL_SEND(0x98, 0x40);
	TEST_ASSERT(take_nonce(), "take_nonce() is false");
	build(net_key, 0x81, 0, unlock, sizeof(unlock));
	send_from(&other, DUT, last, last_len);
	TEST_ASSERT(lock_cb_state == -1, "lock_cb_state is %lld, not -1",
		    (long long)(lock_cb_state));

	/* No nonce by broadcast. */
	{
		const uint8_t get[] = {0x98, 0x40};

		send_from(&ctl, ZWAVE_NODE_ID_BROADCAST, get, sizeof(get));
		EXPECT_NONE(&ctl, 0x98);
	}

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s0_authenticity");
}

/** A command in two frames, and one that comes back in two. */
static void test_s0_two_frames(void)
{
	int err;
	TEST_START("s0_two_frames");
	before();

	/* Association Set with many nodes, supervised. */
	uint8_t cmd[PART + 6] = {0x6C, 0x01, 0x05, PART + 2, 0x85, 0x01, 0x01, CTL};
	uint8_t report[ZWAVE_RADIO_MAX_FRAME_SIZE];
	size_t len;

	grant();
	for (size_t i = 8; i < sizeof(cmd); i++) {
		cmd[i] = CTL;
	}
	CTL_SEND(0x98, 0x40);
	TEST_ASSERT(take_nonce(), "take_nonce() is false");
	build(net_key, 0xC1, SEQUENCED | 3, cmd, PART);
	send_from(&ctl, DUT, last, last_len);
	TEST_ASSERT(take_nonce(), "no nonce for the second frame");
	build(net_key, 0x81, SEQUENCED | SECOND | 3, &cmd[PART], sizeof(cmd) - PART);
	send_from(&ctl, DUT, last, last_len);
	S0_EXPECT(net_key, 0x6C, 0x02, 0x05, 0xFF, 0x00);

	/* The longest command. */
	for (size_t i = 0; i < sizeof(report); i++) {
		report[i] = i;
	}
	err = zwave_cc_send(CTL, ZWAVE_SEC_S0, report, ZWAVE_S0_CMD_MAX + 1);
	TEST_ASSERT(err == -EMSGSIZE, "zwave_cc_send returned %d, not -EMSGSIZE", err);
	ctl.log_len = 0;
	err = zwave_cc_send(CTL, ZWAVE_SEC_S0, report, ZWAVE_S0_CMD_MAX);
	TEST_ASSERT(err == 0, "zwave_cc_send failed (err %d)", err);
	k_sleep(SETTLE);
	{
		uint8_t got[2 * ZWAVE_S0_CMD_MAX];

		len = s0_receive(net_key, got);
		TEST_ASSERT(len == ZWAVE_S0_CMD_MAX, "len is %lld, not ZWAVE_S0_CMD_MAX",
			    (long long)(len));
		TEST_ASSERT(memcmp(got, report, len) == 0, "got differs from report");
	}

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s0_two_frames");
}

/** Commands wait for each other; one without a nonce does not hold up the next for ever. */
static void test_s0_queue(void)
{
	int err;
	TEST_START("s0_queue");
	before();

	const uint8_t a[] = {0x20, 0x03, 0x01}, b[] = {0x20, 0x03, 0x02}, c[] = {0x20, 0x03, 0x03};
	uint8_t got[ZWAVE_RADIO_MAX_FRAME_SIZE];

	grant();
	ctl.log_len = 0;
	err = zwave_cc_send(CTL, ZWAVE_SEC_S0, a, sizeof(a));
	TEST_ASSERT(err == 0, "zwave_cc_send failed (err %d)", err);
	err = zwave_cc_send(CTL, ZWAVE_SEC_S0, b, sizeof(b));
	TEST_ASSERT(err == 0, "zwave_cc_send failed (err %d)", err);
	err = zwave_cc_send(CTL, ZWAVE_SEC_S0, c, sizeof(c));
	TEST_ASSERT(err == 0, "zwave_cc_send failed (err %d)", err);
	k_sleep(SETTLE);
	/* a gets no nonce. */
	ctl.log_len = 0;
	k_sleep(K_SECONDS(3));
	TEST_ASSERT(s0_receive(net_key, got) == sizeof(b),
		    "s0_receive(net_key, got) is not sizeof(b)");
	TEST_ASSERT(memcmp(got, b, sizeof(b)) == 0, "got differs from b");
	/* The Nonce Get for c came right after b. */
	TEST_ASSERT(s0_receive(net_key, got) == sizeof(c),
		    "s0_receive(net_key, got) is not sizeof(c)");
	TEST_ASSERT(memcmp(got, c, sizeof(c)) == 0, "got differs from c");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s0_queue");
}

/** What is supported at S0, and what is answered without encryption. */
static void test_s0_supported(void)
{
	TEST_START("s0_supported");
	before();

	uint8_t list[ZWAVE_RADIO_MAX_FRAME_SIZE];
	const struct logged *l;
	size_t len;

	/* Listed before inclusion, and still after S0 bootstrapping. */
	CTL_SEND(0x01, 0x02);
	l = find(&ctl, (const uint8_t[]){0x01, 0x01}, 2);
	TEST_ASSERT(l != NULL, "l is NULL");
	TEST_ASSERT(memchr(&l->data[8], ZWAVE_CC_SECURITY_0, l->len - 8) != NULL,
		    "memchr(&l->data[8], ZWAVE_CC_SECURITY_0, l->len - 8) is NULL");

	/* No key: nothing without encryption. */
	CTL_SEND(0x72, 0x04);
	EXPECT_NONE(&ctl, 0x72);

	grant();
	CTL_SEND(0x01, 0x02);
	l = find(&ctl, (const uint8_t[]){0x01, 0x01}, 2);
	TEST_ASSERT(l != NULL, "l is NULL");
	TEST_ASSERT(memchr(&l->data[8], ZWAVE_CC_SECURITY_0, l->len - 8) != NULL,
		    "memchr(&l->data[8], ZWAVE_CC_SECURITY_0, l->len - 8) is NULL");
	TEST_ASSERT(memchr(&l->data[8], ZWAVE_CC_DOOR_LOCK, l->len - 8) == NULL,
		    "memchr(&l->data[8], ZWAVE_CC_DOOR_LOCK, l->len - 8) is not NULL");

	S0_SEND(net_key, 0x98, 0x02);
	len = s0_receive(net_key, list);
	TEST_ASSERT(memcmp(list, ((uint8_t[]){0x98, 0x03, 0x00}), 3) == 0,
		    "list differs from ((uint8_t[]){0x98, 0x03, 0x00})");
	TEST_ASSERT(memchr(&list[3], ZWAVE_CC_DOOR_LOCK, len - 3) != NULL,
		    "memchr(&list[3], ZWAVE_CC_DOOR_LOCK, len - 3) is NULL");
	TEST_ASSERT(memchr(&list[3], ZWAVE_CC_SECURITY_0, len - 3) == NULL,
		    "memchr(&list[3], ZWAVE_CC_SECURITY_0, len - 3) is not NULL");
	TEST_ASSERT(memchr(&list[3], ZWAVE_CC_SECURITY_2, len - 3) == NULL,
		    "memchr(&list[3], ZWAVE_CC_SECURITY_2, len - 3) is not NULL");

	/* Of the secure commands only the Manufacturer Specific Get (5046 3.2.30.1). */
	CTL_SEND(0x72, 0x04);
	EXPECT(&ctl, 0x72, 0x05, 0x12, 0x34, 0x00, 0x01, 0x00, 0x02);
	CTL_SEND(0x62, 0x01, 0x00);
	TEST_ASSERT(lock_cb_state == -1, "lock_cb_state is %lld, not -1",
		    (long long)(lock_cb_state));
	CTL_SEND(0x98, 0x02);
	EXPECT_NONE(&ctl, 0x98);

	/* With an S2 key S0 is not the highest class: an empty list, and no lock commands. */
	zwave_s2_stored()->granted = BIT(ZWAVE_SEC_S2_ACCESS - 1);
	S0_SEND(net_key, 0x98, 0x02);
	S0_EXPECT(net_key, 0x98, 0x03, 0x00);
	S0_SEND(net_key, 0x62, 0x01, 0x00);
	TEST_ASSERT(lock_cb_state == -1, "lock_cb_state is %lld, not -1",
		    (long long)(lock_cb_state));

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s0_supported");
}

static const struct bst_test_instance s0_tests[] = {
	{.test_id = "s0_bootstrapping", .test_main_f = test_s0_bootstrapping},
	{.test_id = "s0_bootstrapping_refused", .test_main_f = test_s0_bootstrapping_refused},
	{.test_id = "s0_authenticity", .test_main_f = test_s0_authenticity},
	{.test_id = "s0_two_frames", .test_main_f = test_s0_two_frames},
	{.test_id = "s0_queue", .test_main_f = test_s0_queue},
	{.test_id = "s0_supported", .test_main_f = test_s0_supported},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_s0_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, s0_tests);
}
