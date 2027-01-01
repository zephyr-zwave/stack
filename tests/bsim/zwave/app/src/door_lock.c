/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Door Lock Device Type tests after 5046 clauses 2.2.40 and 7.2.6.8.3.
 */

#include "harness.h"

/** Requested Keys bit of S2 Authenticated (5046 Table 4.19). */
#define KEY_AUTH   BIT(ZWAVE_SEC_S2_AUTH - 1)
/** Requested Keys bit of S2 Access Control. */
#define KEY_ACCESS BIT(ZWAVE_SEC_S2_ACCESS - 1)
/** The Security Class of a lock. */
#define ACCESS     ZWAVE_SEC_S2_ACCESS

static const struct zwave_app_info info = {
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

/** Start the node as if S2 bootstrapping had granted one key. */
static void grant(uint8_t sec)
{
	int err;
	struct zwave_s2_stored *s = zwave_s2_stored();

	s->granted = BIT(sec - 1);
	memcpy(s->keys[sec - 1], net_key, S2_KEY_LEN);
	err = s2_network_key_expand(net_key, &cs.keys[sec]);
	TEST_ASSERT(err == 0, "s2_network_key_expand failed (err %d)", err);
	err = zwave_app_start(HOME_ID, DUT);
	TEST_ASSERT(err == 0, "zwave_app_start failed (err %d)", err);
}

static void before(void)
{
	memset(&cs, 0, sizeof(cs));
	harness_start(&info, &cb);
	zwave_app_lock_bolt(true);
	zwave_app_lock_update(true);
	k_sleep(SETTLE);
	lock_cb_state = -1;
}

/** Operation Set, Get and Report; modes that are not advertised are ignored. */
static void test_operation(void)
{
	TEST_START("operation");
	before();

	grant(ACCESS);

	CS_SEND(ACCESS, 0x62, 0x02);
	CS_EXPECT(ACCESS, 0x62, 0x03, 0xFF, 0x00, 0x00, 0xFE, 0xFE, 0xFF, 0x00);

	CS_SEND(ACCESS, 0x62, 0x01, 0x00);
	TEST_ASSERT(lock_cb_state == 0, "lock_cb_state is %lld, not 0", (long long)(lock_cb_state));
	TEST_ASSERT(!zwave_app_lock_get(), "zwave_app_lock_get is true");
	CS_SEND(ACCESS, 0x62, 0x02);
	CS_EXPECT(ACCESS, 0x62, 0x03, 0x00, 0x00, 0x02, 0xFE, 0xFE, 0x00, 0x00);

	/* Unsecured with timeout, a mode of timed operation: refused, also to Supervision. */
	lock_cb_state = -1;
	CS_SEND(ACCESS, 0x6C, 0x01, 0x05, 0x03, 0x62, 0x01, 0x01);
	CS_EXPECT(ACCESS, 0x6C, 0x02, 0x05, 0x02, 0x00);
	TEST_ASSERT(lock_cb_state == -1, "lock_cb_state is %lld, not -1",
		    (long long)(lock_cb_state));

	CS_SEND(ACCESS, 0x62, 0x01, 0xFF);
	TEST_ASSERT(lock_cb_state == 1, "lock_cb_state is %lld, not 1", (long long)(lock_cb_state));

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("operation");
}

/** The one configuration, and what the lock can do. */
static void test_configuration_and_capabilities(void)
{
	TEST_START("configuration_and_capabilities");
	before();

	grant(ACCESS);

	/* Timed operation is not supported: nothing changes. */
	CS_SEND(ACCESS, 0x62, 0x04, 0x02, 0xFF, 0x01, 0x1E, 0x00, 0x05, 0x00, 0x05, 0x03);
	CS_SEND(ACCESS, 0x62, 0x05);
	CS_EXPECT(ACCESS, 0x62, 0x06, 0x01, 0x00, 0xFE, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x00);
	CS_SEND(ACCESS, 0x62, 0x07);
	CS_EXPECT(ACCESS, 0x62, 0x08, 0x01, 0x02, 0x02, 0x00, 0xFF, 0x00, 0x02, 0x00);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("configuration_and_capabilities");
}

/** Basic maps to the Door Lock Mode. */
static void test_basic(void)
{
	TEST_START("basic");
	before();

	grant(ACCESS);

	CS_SEND(ACCESS, 0x20, 0x01, 0x00);
	TEST_ASSERT(lock_cb_state == 0, "lock_cb_state is %lld, not 0", (long long)(lock_cb_state));
	CS_SEND(ACCESS, 0x20, 0x02);
	CS_EXPECT(ACCESS, 0x20, 0x03, 0x00, 0x00, 0x00);
	CS_SEND(ACCESS, 0x20, 0x01, 0xFF);
	TEST_ASSERT(lock_cb_state == 1, "lock_cb_state is %lld, not 1", (long long)(lock_cb_state));
	CS_SEND(ACCESS, 0x20, 0x02);
	CS_EXPECT(ACCESS, 0x20, 0x03, 0xFF, 0xFF, 0x00);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("basic");
}

/** Locking by hand is reported to the Lifeline (5032 registry), which lists both reports. */
static void test_lifeline(void)
{
	TEST_START("lifeline");
	before();

	uint8_t list[ZWAVE_RADIO_MAX_FRAME_SIZE];
	size_t len;
	int found = 0;

	grant(ACCESS);
	CS_SEND(ACCESS, 0x59, 0x05, 0x00, 0x01);
	len = cs_decrypt(ACCESS, list);
	for (size_t i = 4; i + 1 < len; i += 2) {
		found += list[i] == 0x62 && (list[i + 1] == 0x03 || list[i + 1] == 0x06);
	}
	TEST_ASSERT(found == 2, "found is %lld, not 2", (long long)(found));

	CS_SEND(ACCESS, 0x85, 0x01, 0x01, CTL);
	ctl.log_len = 0;
	zwave_app_lock_update(false);
	k_sleep(SETTLE);
	CS_EXPECT_SUPERVISED(ACCESS, 0x62, 0x03, 0x00, 0x00, 0x02, 0xFE, 0xFE, 0x00, 0x00);
	TEST_ASSERT(lock_cb_state == -1, "the application did it itself");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lifeline");
}

/** The lock asks for the S2 Access Control key only. */
static void test_requested_key(void)
{
	TEST_START("requested_key");
	before();

	zwave_s2_included();
	CTL_SEND(0x9F, 0x04);
	EXPECT(&ctl, 0x9F, 0x05, 0x04, 0x02, 0x01, KEY_ACCESS);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("requested_key");
}

/** Without the S2 Access Control key the lock cannot be operated (5046 clause 7.2.6.8.3). */
static void test_other_keys_refused(void)
{
	TEST_START("other_keys_refused");
	before();

	/* No key. */
	CTL_SEND(0x62, 0x01, 0x00);
	CTL_SEND(0x20, 0x01, 0x00);
	TEST_ASSERT(lock_cb_state == -1, "lock_cb_state is %lld, not -1",
		    (long long)(lock_cb_state));
	CTL_SEND(0x62, 0x02);
	EXPECT_NONE(&ctl, 0x62);

	/* Only S2 Authenticated: neither with it nor without encryption. */
	grant(ZWAVE_SEC_S2_AUTH);
	TEST_ASSERT(zwave_s2_stored()->granted == KEY_AUTH,
		    "zwave_s2_stored()->granted is not KEY_AUTH");
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_S2_AUTH,
		    "zwave_s2_highest() is not ZWAVE_SEC_S2_AUTH");
	CS_SEND(ZWAVE_SEC_S2_AUTH, 0x62, 0x01, 0x00);
	CTL_SEND(0x62, 0x01, 0x00);
	TEST_ASSERT(lock_cb_state == -1, "lock_cb_state is %lld, not -1",
		    (long long)(lock_cb_state));
	/* S2 Commands Supported Get: an empty list. */
	CS_SEND(ZWAVE_SEC_S2_AUTH, 0x9F, 0x0D);
	CS_EXPECT(ZWAVE_SEC_S2_AUTH, 0x9F, 0x0E);

	/* S2 Access Control, but the command comes without encryption. */
	grant(ACCESS);
	CTL_SEND(0x62, 0x01, 0x00);
	TEST_ASSERT(lock_cb_state == -1, "lock_cb_state is %lld, not -1",
		    (long long)(lock_cb_state));
	TEST_ASSERT(zwave_app_lock_get(), "zwave_app_lock_get() is false");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("other_keys_refused");
}

/** The NIF never lists what needs the key. */
static void test_nif(void)
{
	TEST_START("nif");
	before();

	const struct logged *l;

	CTL_SEND(0x01, 0x02); /* Request Node Information */
	l = find(&ctl, (const uint8_t[]){0x01, 0x01}, 2);
	TEST_ASSERT(l != NULL, "l is NULL");
	TEST_ASSERT(memchr(&l->data[8], ZWAVE_CC_DOOR_LOCK, l->len - 8) == NULL,
		    "memchr(&l->data[8], ZWAVE_CC_DOOR_LOCK, l->len - 8) is not NULL");
	TEST_ASSERT(memchr(&l->data[8], ZWAVE_CC_SECURITY_2, l->len - 8) != NULL,
		    "memchr(&l->data[8], ZWAVE_CC_SECURITY_2, l->len - 8) is NULL");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("nif");
}

/** While the bolt is not out the door is unsecured; a bolt that comes out secures it. */
static void test_bolt(void)
{
	TEST_START("bolt");
	before();

	grant(ACCESS);

	zwave_app_lock_bolt(false);
	k_sleep(SETTLE);
	TEST_ASSERT(!zwave_app_lock_get(), "locked with the bolt in");
	CS_SEND(ACCESS, 0x62, 0x02);
	CS_EXPECT(ACCESS, 0x62, 0x03, 0x00, 0x00, 0x02, 0xFE, 0xFE, 0xFF, 0x00);

	/* Secured by command: still not, until the bolt is out. */
	CS_SEND(ACCESS, 0x62, 0x01, 0xFF);
	CS_SEND(ACCESS, 0x20, 0x02);
	CS_EXPECT(ACCESS, 0x20, 0x03, 0x00, 0xFF, 0x00);

	zwave_app_lock_bolt(true);
	k_sleep(SETTLE);
	TEST_ASSERT(zwave_app_lock_get(), "not locked with the bolt out");
	CS_SEND(ACCESS, 0x62, 0x02);
	CS_EXPECT(ACCESS, 0x62, 0x03, 0xFF, 0x00, 0x00, 0xFE, 0xFE, 0xFF, 0x00);

	/* Unsecured by command: a bolt pushed in and out again secures it. */
	CS_SEND(ACCESS, 0x62, 0x01, 0x00);
	zwave_app_lock_bolt(false);
	zwave_app_lock_bolt(true);
	k_sleep(SETTLE);
	TEST_ASSERT(zwave_app_lock_get(), "a bolt that came out did not lock");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("bolt");
}

static const struct bst_test_instance door_lock_tests[] = {
	{.test_id = "operation", .test_main_f = test_operation},
	{.test_id = "bolt", .test_main_f = test_bolt},
	{.test_id = "configuration_and_capabilities",
	 .test_main_f = test_configuration_and_capabilities},
	{.test_id = "basic", .test_main_f = test_basic},
	{.test_id = "lifeline", .test_main_f = test_lifeline},
	{.test_id = "requested_key", .test_main_f = test_requested_key},
	{.test_id = "other_keys_refused", .test_main_f = test_other_keys_refused},
	{.test_id = "nif", .test_main_f = test_nif},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_door_lock_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, door_lock_tests);
}
