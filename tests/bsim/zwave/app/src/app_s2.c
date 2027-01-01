/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Tests of Security 2.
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

/** S2 bootstrapping, then commands only at the granted class (5046 clauses 4.2.6.6.4,
 * 4.2.6.1.3 and 4.2.6.8).
 */
static void test_s2_bootstrap(void)
{
	int err;
	TEST_START("s2_bootstrap");
	before();

	const struct logged *l;

	s2_bootstrap();

	/* The NIF keeps only the always non-secure command classes. */
	CTL_SEND(0x01, 0x02);
	l = find(&ctl, (const uint8_t[]){0x01, 0x01}, 2);
	TEST_ASSERT(l != NULL, "l is NULL");
	TEST_ASSERT(memchr(&l->data[7], 0x9F, l->len - 7) != NULL,
		    "memchr(&l->data[7], 0x9F, l->len - 7) is NULL");
	TEST_ASSERT(memchr(&l->data[7], 0x25, l->len - 7) == NULL,
		    "Binary Switch still non-secure");

	/* Non-secure Binary Switch Set is ignored, the secure one works and is answered. */
	CTL_SEND(0x25, 0x01, 0xFF);
	TEST_ASSERT(switch_cb_state == -1, "switch_cb_state is %lld, not -1",
		    (long long)(switch_cb_state));
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x01, 0xFF);
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x02);
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x03, 0xFF, 0xFF, 0x00);

	/* Commands Supported Report lists the secure command classes only. */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x0D);
	{
		uint8_t pt[ZWAVE_RADIO_MAX_FRAME_SIZE];
		size_t n = cs_decrypt(ZWAVE_SEC_S2_UNAUTH, pt);

		TEST_ASSERT(n > 2, "n is %lld, not above 2", (long long)(n));
		TEST_ASSERT(pt[1] == 0x0E, "pt[1] is %lld, not 0x0E", (long long)(pt[1]));
		TEST_ASSERT(memchr(&pt[2], 0x25, n - 2) != NULL,
			    "memchr(&pt[2], 0x25, n - 2) is NULL");
		TEST_ASSERT(memchr(&pt[2], 0x9F, n - 2) == NULL,
			    "memchr(&pt[2], 0x9F, n - 2) is not NULL");
		TEST_ASSERT(memchr(&pt[2], 0x55, n - 2) == NULL,
			    "memchr(&pt[2], 0x55, n - 2) is not NULL");
	}

	/* A frame that does not authenticate gets a Nonce Report with SOS. */
	cs.span_sec = ZWAVE_SEC_S2_UNAUTH;
	memset(&cs.span, 0, sizeof(cs.span));
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x01, 0x00);
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x9F, 0x02}, 2) != NULL,
		    "find(&ctl, (const uint8_t[]){0x9F, 0x02}, 2) is NULL");
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));

	/* The keys survive a reboot; a reset forgets them. */
	reboot();
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_S2_UNAUTH,
		    "zwave_s2_highest() is not ZWAVE_SEC_S2_UNAUTH");
	err = zwave_app_reset_locally();
	TEST_ASSERT(err == 0, "zwave_app_reset_locally failed (err %d)", err);
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_NONE,
		    "zwave_s2_highest() is not ZWAVE_SEC_NONE");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_bootstrap");
}

/** Reset from another thread, as this one answers the node. */
static void reset_work_fn(struct k_work *work)
{
	ARG_UNUSED(work);

	(void)zwave_app_reset_locally();
}

/** A repeated frame is dropped, readable or not: no second nonce (5046 clause 4.2.6.5). */
static void test_s2_duplicate(void)
{
	TEST_START("s2_duplicate");
	before();

	uint8_t bad[ZWAVE_RADIO_MAX_FRAME_SIZE];

	s2_bootstrap();
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x01, 0xFF);
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));
	switch_cb_state = -1;
	ctl.log_len = 0;
	send_from(&ctl, DUT, cs.last, cs.last_len);
	EXPECT_NONE(&ctl, 0x9F, 0x02);
	TEST_ASSERT(switch_cb_state == -1, "switch_cb_state is %lld, not -1",
		    (long long)(switch_cb_state));
	/* The SPAN is still in step. */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x01, 0x00);
	TEST_ASSERT(switch_cb_state == 0, "switch_cb_state is %lld, not 0",
		    (long long)(switch_cb_state));

	/* A new one that cannot be read gets one nonce. */
	memcpy(bad, cs.last, cs.last_len);
	bad[2] = ++cs.seq;
	ctl.log_len = 0;
	send_from(&ctl, DUT, bad, cs.last_len);
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x9F, 0x02}, 2) != NULL, "no Nonce Report");
	ctl.log_len = 0;
	send_from(&ctl, DUT, bad, cs.last_len);
	EXPECT_NONE(&ctl, 0x9F, 0x02);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_duplicate");
}

/** The reset notification asks for a nonce first: the controller may have restarted. */
static void test_s2_reset_locally(void)
{
	int err;
	TEST_START("s2_reset_locally");
	before();

	static K_WORK_DEFINE(reset_work, reset_work_fn);

	s2_bootstrap();
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x85, 0x01, 0x01, CTL);
	ctl.log_len = 0;
	k_work_submit(&reset_work);
	k_sleep(SETTLE);
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x9F, 0x01}, 2) != NULL, "no Nonce Get");
	cs_nonce_report();
	k_sleep(SETTLE);
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x5A, 0x01);
	err = zwave_nwk_node_id(zwave_app_nwk());
	TEST_ASSERT(err == 0, "zwave_nwk_node_id failed (err %d)", err);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_reset_locally");
}

/** Time between two repetitions of a supervised report, or more. */
#define REPEATED K_MSEC(1100)

/** With S2, a Lifeline report is repeated until a Supervision Report confirms it. */
static void test_s2_lifeline_supervised(void)
{
	TEST_START("s2_lifeline_supervised");
	before();

	uint8_t sid, next;

	s2_bootstrap();
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x85, 0x01, 0x01, CTL);
	ctl.log_len = 0;
	zwave_app_switch_update(true);
	k_sleep(SETTLE);
	sid = CS_EXPECT_SUPERVISED(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x03, 0xFF, 0xFF, 0x00);

	/* Not confirmed by another session, nor non-securely. */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x02, (sid - 1) & 0x3F, 0xFF, 0x00);
	CTL_SEND(0x6C, 0x02, sid, 0xFF, 0x00);
	k_sleep(REPEATED);
	next = CS_EXPECT_SUPERVISED(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x03, 0xFF, 0xFF, 0x00);
	TEST_ASSERT(next == ((sid + 1) & 0x3F), "a repetition is a new session");

	/* Confirmed: not sent again. */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x02, next, 0xFF, 0x00);
	k_sleep(K_SECONDS(10));
	EXPECT_NONE(&ctl, 0x9F);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_lifeline_supervised");
}

/** A controller that restarted has no SPAN: the repetition reaches it. */
static void test_s2_lifeline_controller_restart(void)
{
	TEST_START("s2_lifeline_controller_restart");
	before();

	uint8_t sid;

	s2_bootstrap();
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x85, 0x01, 0x01, CTL);
	ctl.log_len = 0;
	zwave_app_switch_update(true);
	k_sleep(SETTLE);
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x9F, 0x03}, 2) != NULL,
		    "find(&ctl, (const uint8_t[]){0x9F, 0x03}, 2) is NULL");
	cs_nonce_report();
	k_sleep(REPEATED);
	sid = CS_EXPECT_SUPERVISED(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x03, 0xFF, 0xFF, 0x00);
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x02, sid, 0xFF, 0x00);
	k_sleep(K_SECONDS(10));
	EXPECT_NONE(&ctl, 0x9F);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_lifeline_controller_restart");
}

/** A newer report replaces the unconfirmed one, which is given up after three repetitions. */
static void test_s2_lifeline_unconfirmed(void)
{
	TEST_START("s2_lifeline_unconfirmed");
	before();

	s2_bootstrap();
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x85, 0x01, 0x01, CTL);
	ctl.log_len = 0;
	zwave_app_switch_update(true);
	k_sleep(SETTLE);
	(void)CS_EXPECT_SUPERVISED(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x03, 0xFF, 0xFF, 0x00);

	ctl.log_len = 0;
	zwave_app_switch_update(false);
	k_sleep(SETTLE);
	for (int i = 0; i < 4; i++) {
		(void)CS_EXPECT_SUPERVISED(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x03, 0x00, 0x00, 0x00);
		TEST_ASSERT(ctl.log_len == 1, "ctl.log_len is %lld, not 1",
			    (long long)(ctl.log_len));
		ctl.log_len = 0;
		k_sleep(K_MSEC(1000 << i));
	}
	k_sleep(K_SECONDS(20));
	TEST_ASSERT(ctl.log_len == 0, "not given up");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_lifeline_unconfirmed");
}

/** Bad KEX Sets are refused; an authenticated grant obfuscates the DSK (5046 4.2.6.6.5). */
static void test_s2_kex_checks(void)
{
	TEST_START("s2_kex_checks");
	before();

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
	TEST_ASSERT(l != NULL, "l is NULL");
	TEST_ASSERT(l->data[3] == 0, "l->data[3] is %lld, not 0", (long long)(l->data[3]));
	TEST_ASSERT(l->data[4] == 0, "l->data[4] is %lld, not 0", (long long)(l->data[4]));
	CTL_SEND(0x9F, 0x07, 0x06); /* KEX Fail: cancel */
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_NONE,
		    "zwave_s2_highest() is not ZWAVE_SEC_NONE");

	/* Outside bootstrapping KEX commands get no answer. */
	CTL_SEND(0x9F, 0x04);
	EXPECT_NONE(&ctl, 0x9F, 0x05);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_kex_checks");
}

/** Two keys: the command classes answer at the highest only (5046 4.2.6.1.3, 4.2.6.8.1). */
static void test_s2_two_keys(void)
{
	TEST_START("s2_two_keys");
	before();

	uint8_t pt[ZWAVE_RADIO_MAX_FRAME_SIZE];

	s2_bootstrap_keys(0x03);
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_S2_AUTH,
		    "zwave_s2_highest() is not ZWAVE_SEC_S2_AUTH");

	CS_SEND(ZWAVE_SEC_S2_AUTH, 0x9F, 0x0D); /* Commands Supported Get */
	TEST_ASSERT(cs_decrypt(ZWAVE_SEC_S2_AUTH, pt) > 2,
		    "cs_decrypt(ZWAVE_SEC_S2_AUTH, pt) is not above 2");
	CS_SEND(ZWAVE_SEC_S2_AUTH, 0x25, 0x01, 0xFF);
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));

	/* At the lower class: an empty list, no Binary Switch, but Z-Wave Plus Info. */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x0D);
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x0E);
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x01, 0x00);
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x5E, 0x01);
	TEST_ASSERT(cs_decrypt(ZWAVE_SEC_S2_UNAUTH, pt) > 2,
		    "cs_decrypt(ZWAVE_SEC_S2_UNAUTH, pt) is not above 2");
	TEST_ASSERT(pt[1] == 0x02, "pt[1] is %lld, not 0x02", (long long)(pt[1]));
	/* Nor NLS. */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x01, 0x01, 0x03, 0x9F, 0x13, 0x01);
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x02, 0x01, 0x00, 0x00);
	CS_SEND(ZWAVE_SEC_S2_AUTH, 0x9F, 0x11);
	CS_EXPECT(ZWAVE_SEC_S2_AUTH, 0x9F, 0x12, 0x01);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_two_keys");
}

/** No key granted: the node ends the bootstrapping and works non-securely (step 19). */
static void test_s2_no_keys(void)
{
	TEST_START("s2_no_keys");
	before();

	s2_bootstrap_keys(0x00);
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_NONE,
		    "zwave_s2_highest() is not ZWAVE_SEC_NONE");
	CTL_SEND(0x25, 0x01, 0xFF);
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_no_keys");
}

/** The echo flag in the first KEX Set ends the bootstrapping (5046 clause 4.2.6.7.3). */
static void test_s2_kex_set_echo(void)
{
	TEST_START("s2_kex_set_echo");
	before();

	zwave_s2_included();
	CTL_SEND(0x9F, 0x04);
	CTL_SEND(0x9F, 0x06, 0x01, 0x02, 0x01, 0x01);
	CTL_SEND(0x9F, 0x06, 0x00, 0x02, 0x01, 0x01);
	EXPECT_NONE(&ctl, 0x9F, 0x08);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_kex_set_echo");
}

/** Reserved bits of the granted keys are ignored, and echoed (5046 Table 4.19). */
static void test_s2_kex_set_reserved(void)
{
	TEST_START("s2_kex_set_reserved");
	before();

	s2_temp_channel(0x09);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_kex_set_reserved");
}

/** The interrupt points B1, B3 and B4 (5046 Table 4.15), and a key not verified. */
static void test_s2_interrupts(void)
{
	TEST_START("s2_interrupts");
	before();

	uint8_t report[3 + S2_KEY_LEN] = {0x9F, 0x0A, 0x02};

	zwave_s2_included();
	CTL_SEND(0x9F, 0x04);
	CTL_SEND(0x9F, 0x06, 0x02, 0x02, 0x01, 0x01); /* CSA, not requested */
	EXPECT(&ctl, 0x9F, 0x07, 0x01);

	s2_temp_channel(0x01);
	CS_SEND(ZWAVE_SEC_TEMP, 0x9F, 0x05, 0x05, 0x02, 0x01, 0x01); /* fewer keys */
	CS_EXPECT(ZWAVE_SEC_TEMP, 0x9F, 0x07, 0x07);

	s2_temp_channel(0x01);
	CS_SEND(ZWAVE_SEC_TEMP, 0x9F, 0x05, 0x05, 0x02, 0x01, 0x03);
	CS_EXPECT(ZWAVE_SEC_TEMP, 0x9F, 0x09, 0x01);
	cs_send(ZWAVE_SEC_TEMP, report, sizeof(report)); /* another key */
	CS_EXPECT(ZWAVE_SEC_TEMP, 0x9F, 0x07, 0x0A);

	s2_temp_channel(0x01);
	CS_SEND(ZWAVE_SEC_TEMP, 0x9F, 0x05, 0x05, 0x02, 0x01, 0x03);
	CS_EXPECT(ZWAVE_SEC_TEMP, 0x9F, 0x09, 0x01);
	s2_send_key(ZWAVE_SEC_S2_UNAUTH);
	CS_SEND(ZWAVE_SEC_TEMP, 0x9F, 0x0C, 0x00);
	EXPECT_NONE(&ctl, 0x9F, 0x03);
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_NONE,
		    "zwave_s2_highest() is not ZWAVE_SEC_NONE");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_interrupts");
}

/* The time-outs of the joining node, with their tolerance (5046 Table 4.16). */

/** TB2, for KEX Set: 230 to 250 s. */
static void test_s2_timers_kex_set(void)
{
	TEST_START("s2_timers_kex_set");
	before();

	zwave_s2_included();
	CTL_SEND(0x9F, 0x04);
	k_sleep(K_SECONDS(229));
	CTL_SEND(0x9F, 0x06, 0x00, 0x02, 0x01, 0x01);
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x9F, 0x08}, 2) != NULL, "too short");
	CTL_SEND(0x9F, 0x07, 0x06);

	zwave_s2_included();
	CTL_SEND(0x9F, 0x04);
	k_sleep(K_SECONDS(250));
	CTL_SEND(0x9F, 0x06, 0x00, 0x02, 0x01, 0x01);
	EXPECT_NONE(&ctl, 0x9F);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_timers_kex_set");
}

/** KEX Set (Echo): every 10 s for 240 s (5046 clause 4.2.6.6.4 step 16). */
static void test_s2_timers_echo(void)
{
	TEST_START("s2_timers_echo");
	before();

	s2_temp_channel(0x01);
	for (int i = 1; i < 24; i++) {
		ctl.log_len = 0;
		k_sleep(K_SECONDS(10));
		CS_EXPECT(ZWAVE_SEC_TEMP, 0x9F, 0x06, 0x01, 0x02, 0x01, 0x01);
	}
	ctl.log_len = 0;
	k_sleep(K_SECONDS(20));
	EXPECT_NONE(&ctl, 0x9F);
	CS_SEND(ZWAVE_SEC_TEMP, 0x9F, 0x05, 0x05, 0x02, 0x01, 0x03);
	EXPECT_NONE(&ctl, 0x9F, 0x03);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_timers_echo");
}

/** TB1, for KEX Get: 25 to 35 s. TB3 to TB5: 8 to 12 s. */
static void test_s2_timers_short(void)
{
	TEST_START("s2_timers_short");
	before();

	uint8_t pub_b[S2_X25519_LEN];

	zwave_s2_included();
	k_sleep(K_MSEC(24500));
	CTL_SEND(0x9F, 0x04);
	EXPECT(&ctl, 0x9F, 0x05, 0x04, 0x02, 0x01, 0x03);
	CTL_SEND(0x9F, 0x07, 0x06);
	zwave_s2_included();
	k_sleep(K_SECONDS(35));
	CTL_SEND(0x9F, 0x04);
	EXPECT_NONE(&ctl, 0x9F);

	/* TB3, for the public key. */
	s2_grant(0x01, pub_b);
	k_sleep(K_MSEC(7500));
	s2_public_key(pub_b);
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x9F, 0x01}, 2) != NULL, "TB3 too short");
	CTL_SEND(0x9F, 0x07, 0x06);
	s2_grant(0x01, pub_b);
	k_sleep(K_SECONDS(12));
	s2_public_key(pub_b);
	EXPECT_NONE(&ctl, 0x9F);

	/* TB4, for the key. */
	s2_temp_channel(0x01);
	CS_SEND(ZWAVE_SEC_TEMP, 0x9F, 0x05, 0x05, 0x02, 0x01, 0x03);
	CS_EXPECT(ZWAVE_SEC_TEMP, 0x9F, 0x09, 0x01);
	k_sleep(K_MSEC(7500));
	s2_send_key(ZWAVE_SEC_S2_UNAUTH);
	/* TB5, for Transfer End. */
	k_sleep(K_SECONDS(12));
	CS_SEND(ZWAVE_SEC_TEMP, 0x9F, 0x0C, 0x02);
	EXPECT_NONE(&ctl, 0x9F, 0x03);
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_NONE,
		    "zwave_s2_highest() is not ZWAVE_SEC_NONE");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_timers_short");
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
	int err;
	uint8_t f[ZWAVE_RADIO_MAX_FRAME_SIZE] = {0x9F, 0x03, ++cs.seq, 0x01, 3, 0x43, group};
	uint8_t aad[64], nonce[S2_KEY_LEN];
	const uint8_t n = 7;

	memcpy(&f[n], cmd, len);
	err = s2_aes(cs.keys[ZWAVE_SEC_S2_UNAUTH].mpan, mpan_state, nonce);
	TEST_ASSERT(err == 0, "s2_aes failed (err %d)", err);
	mpan_next(mpan_state);
	err = s2_ccm_encrypt(cs.keys[ZWAVE_SEC_S2_UNAUTH].ccm, nonce, aad,
			     cs_aad(aad, CTL, group, f, n + len + S2_TAG_LEN, n), &f[n], len);
	TEST_ASSERT(err == 0, "s2_ccm_encrypt failed (err %d)", err);
	send_from(&ctl, ZWAVE_NODE_ID_BROADCAST, f, n + len + S2_TAG_LEN);
}

/** S2 Multicast: MPAN delivery, multicast frames, follow-ups and MOS (5046 4.2.6.5.3). */
static void test_s2_multicast(void)
{
	TEST_START("s2_multicast");
	before();

	static const uint8_t on[] = {0x25, 0x01, 0xFF};
	static const uint8_t off[] = {0x25, 0x01, 0x00};
	const uint8_t mgrp[] = {3, 0x43, 7};
	uint8_t mpan_ext[19] = {19, 0x42, 7};

	s2_bootstrap();

	/* A group the node does not know: ignored. */
	cs_multicast(7, on, sizeof(on));
	TEST_ASSERT(switch_cb_state == -1, "switch_cb_state is %lld, not -1",
		    (long long)(switch_cb_state));

	/* The MPAN comes in a singlecast frame; then multicast works. */
	for (size_t i = 0; i < S2_KEY_LEN; i++) {
		mpan_state[i] = 0xA0 + i;
	}
	memcpy(&mpan_ext[3], mpan_state, S2_KEY_LEN);
	cs_send_ext(ZWAVE_SEC_S2_UNAUTH, NULL, 0, mpan_ext, sizeof(mpan_ext), NULL, 0);
	cs_multicast(7, on, sizeof(on));
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));

	/* A singlecast follow-up advances the MPAN by one (5046 Table 4.10). */
	cs_send_ext(ZWAVE_SEC_S2_UNAUTH, mgrp, sizeof(mgrp), NULL, 0, on, sizeof(on));
	EXPECT_NONE(&ctl, 0x9F, 0x02);
	mpan_next(mpan_state);
	cs_multicast(7, off, sizeof(off));
	TEST_ASSERT(switch_cb_state == 0, "switch_cb_state is %lld, not 0",
		    (long long)(switch_cb_state));

	/* A lost multicast frame is skipped by trying ahead. */
	mpan_next(mpan_state);
	cs_multicast(7, on, sizeof(on));
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));

	/* A follow-up for an unknown group gets one Nonce Report with MOS and no REI. */
	{
		const uint8_t other_grp[] = {3, 0x43, 9};

		const struct logged *l;

		cs_send_ext(ZWAVE_SEC_S2_UNAUTH, other_grp, sizeof(other_grp), NULL, 0, off,
			    sizeof(off));
		l = find(&ctl, (const uint8_t[]){0x9F, 0x02}, 2);
		TEST_ASSERT(l != NULL, "no Nonce Report");
		TEST_ASSERT(l->len == 4, "REI sent");
		TEST_ASSERT(l->data[3] == 0x02, "not MOS only");
		cs_send_ext(ZWAVE_SEC_S2_UNAUTH, other_grp, sizeof(other_grp), NULL, 0, off,
			    sizeof(off));
		EXPECT_NONE(&ctl, 0x9F, 0x02);
	}

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_multicast");
}

/** Give the node the MPAN of @p group. */
static void cs_mpan(uint8_t group)
{
	uint8_t ext[19] = {19, 0x42, group};

	memset(mpan_state, group, sizeof(mpan_state));
	memcpy(&ext[3], mpan_state, S2_KEY_LEN);
	cs_send_ext(ZWAVE_SEC_S2_UNAUTH, NULL, 0, ext, sizeof(ext), NULL, 0);
}

/** Five groups at a time, whatever other groups are heard (5046 clause 4.2.6.5.3). */
static void test_s2_multicast_groups(void)
{
	TEST_START("s2_multicast_groups");
	before();

	static const uint8_t on[] = {0x25, 0x01, 0xFF};

	s2_bootstrap();
	for (uint8_t group = 1; group <= 5; group++) {
		cs_mpan(group);
	}
	for (uint8_t group = 11; group <= 15; group++) {
		cs_multicast(group, on, sizeof(on));
	}
	TEST_ASSERT(switch_cb_state == -1, "switch_cb_state is %lld, not -1",
		    (long long)(switch_cb_state));
	for (uint8_t group = 1; group <= 5; group++) {
		switch_cb_state = -1;
		zwave_app_switch_update(false);
		memset(mpan_state, group, sizeof(mpan_state));
		cs_multicast(group, on, sizeof(on));
		TEST_ASSERT(switch_cb_state == 1, "group %u lost", group);
	}

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_multicast_groups");
}

/** A group reported MOS and given no MPAN is forgotten: it can be joined again (4.2.6.5.6). */
static void test_s2_multicast_forget(void)
{
	TEST_START("s2_multicast_forget");
	before();

	static const uint8_t on[] = {0x25, 0x01, 0xFF};
	const uint8_t grp[] = {3, 0x43, 9};

	s2_bootstrap();
	cs_send_ext(ZWAVE_SEC_S2_UNAUTH, grp, sizeof(grp), NULL, 0, on, sizeof(on));
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x9F, 0x02}, 2) != NULL, "no Nonce Report");
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x01, 0x00);
	EXPECT_NONE(&ctl, 0x9F, 0x02);
	cs_send_ext(ZWAVE_SEC_S2_UNAUTH, grp, sizeof(grp), NULL, 0, on, sizeof(on));
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x9F, 0x02}, 2) != NULL, "group not forgotten");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_multicast_forget");
}

/** Supervised follow-up for an unknown group: the Supervision Report carries MOS. */
static void test_s2_multicast_supervised_mos(void)
{
	TEST_START("s2_multicast_supervised_mos");
	before();

	const uint8_t grp[] = {3, 0x43, 11};
	static const uint8_t sup[] = {0x6C, 0x01, 0x03, 0x03, 0x25, 0x01, 0xFF};
	const struct logged *l;
	uint8_t pt[ZWAVE_RADIO_MAX_FRAME_SIZE];

	s2_bootstrap();
	cs_send_ext(ZWAVE_SEC_S2_UNAUTH, grp, sizeof(grp), NULL, 0, sup, sizeof(sup));
	l = find(&ctl, (const uint8_t[]){0x9F, 0x03}, 2);
	TEST_ASSERT(l != NULL, "l is NULL");
	TEST_ASSERT((l->data[3] & 0x01) == 0x01, "no extension");
	TEST_ASSERT(l->data[4] == 2, "not a MOS Extension");
	TEST_ASSERT((l->data[5] & 0x3F) == 0x04, "not a MOS Extension");
	TEST_ASSERT(cs_decrypt(ZWAVE_SEC_S2_UNAUTH, pt) == 5,
		    "cs_decrypt(ZWAVE_SEC_S2_UNAUTH, pt) is not 5");
	TEST_ASSERT(pt[0] == 0x6C, "pt[0] is %lld, not 0x6C", (long long)(pt[0]));
	TEST_ASSERT(pt[3] == 0xFF, "pt[3] is %lld, not 0xFF", (long long)(pt[3]));
	EXPECT_NONE(&ctl, 0x9F, 0x02);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_multicast_supervised_mos");
}

/** A bootstrapping command at the wrong Security Class gets KEX Fail AUTH (5046 4.2.6.6.5). */
static void test_s2_kex_wrong_class(void)
{
	TEST_START("s2_kex_wrong_class");
	before();

	zwave_s2_included();
	CTL_SEND(0x9F, 0x04);
	CTL_SEND(0x9F, 0x06, 0x00, 0x02, 0x01, 0x01);
	/* Network Key Report sent non-securely instead of with the temporary key. */
	CTL_SEND(0x9F, 0x0A, 0x01, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16);
	EXPECT(&ctl, 0x9F, 0x07, 0x07);
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_NONE,
		    "zwave_s2_highest() is not ZWAVE_SEC_NONE");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_kex_wrong_class");
}

/** Network Layer Security: state, then network commands only S2 encrypted (5046 4.2.7). */
static void test_s2_nls(void)
{
	TEST_START("s2_nls");
	before();

	const struct zwave_nwk_route *r;

	s2_bootstrap();
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x11); /* NLS State Get */
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x12, 0x01);

	/* Before NLS, an Assign Return Route works non-securely. */
	CTL_SEND(0x01, 0x0C, CTL, 0x01, OTHER, 0, 0, 0, 0x10);
	TEST_ASSERT(zwave_nwk_return_route(zwave_app_nwk(), CTL, 0) != NULL,
		    "zwave_nwk_return_route(zwave_app_nwk(), CTL, 0) is NULL");

	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x13, 0x01); /* NLS State Set: enable */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x11);
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x12, 0x03);

	/* Now non-securely it is ignored, S2 encrypted it works. */
	CTL_SEND(0x01, 0x0C, OTHER, 0x01, CTL, 0, 0, 0, 0x10);
	TEST_ASSERT(zwave_nwk_return_route(zwave_app_nwk(), OTHER, 0) == NULL,
		    "zwave_nwk_return_route(zwave_app_nwk(), OTHER, 0) is not NULL");
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x01, 0x0C, OTHER, 0x01, CTL, 0, 0, 0, 0x10);
	r = zwave_nwk_return_route(zwave_app_nwk(), OTHER, 0);
	TEST_ASSERT(r != NULL, "r is NULL");
	TEST_ASSERT(r->repeaters[0] == CTL, "r->repeaters[0] is %lld, not CTL",
		    (long long)(r->repeaters[0]));

	/* Answers to encrypted network commands are encrypted. */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x01, 0x05); /* Get Nodes In Range */
	{
		uint8_t pt[ZWAVE_RADIO_MAX_FRAME_SIZE];

		TEST_ASSERT(cs_decrypt(ZWAVE_SEC_S2_UNAUTH, pt) == 3 + 29 + 1,
			    "cs_decrypt(ZWAVE_SEC_S2_UNAUTH, pt) is not 3 + 29 + 1");
		TEST_ASSERT(pt[0] == 0x01, "pt[0] is %lld, not 0x01", (long long)(pt[0]));
		TEST_ASSERT(pt[1] == 0x06, "pt[1] is %lld, not 0x06", (long long)(pt[1]));
	}
	CTL_SEND(0x01, 0x05);
	EXPECT_NONE(&ctl, 0x01, 0x06);

	/* Node Information stays non-secure. */
	CTL_SEND(0x01, 0x02);
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x01, 0x01}, 2) != NULL,
		    "find(&ctl, (const uint8_t[]){0x01, 0x01}, 2) is NULL");

	/* NLS stays enabled across a reboot and cannot be disabled. */
	reboot();
	CTL_SEND(0x01, 0x05);
	EXPECT_NONE(&ctl, 0x01, 0x06);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_nls");
}

/** NLS State Set in a Supervision Get: its status (5046 clause 4.2.7.11). */
static void test_s2_nls_supervised(void)
{
	TEST_START("s2_nls_supervised");
	before();

	s2_bootstrap();
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x01, 0x01, 0x03, 0x9F, 0x13, 0x01);
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x02, 0x01, 0xFF, 0x00);
	/* Reserved: refused, and NLS stays on. */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x01, 0x02, 0x03, 0x9F, 0x13, 0x00);
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x02, 0x02, 0x02, 0x00);
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x11);
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x12, 0x03);

	/* A covered network command, supervised: Assign Return Route. */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x01, 0x03, 0x09, 0x01, 0x0C, OTHER, 0x01, CTL, 0, 0, 0,
		0x10);
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x02, 0x03, 0xFF, 0x00);
	TEST_ASSERT(zwave_nwk_return_route(zwave_app_nwk(), OTHER, 0) != NULL,
		    "zwave_nwk_return_route(zwave_app_nwk(), OTHER, 0) is NULL");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_nls_supervised");
}

static const struct bst_test_instance app_s2_tests[] = {
	{.test_id = "s2_bootstrap", .test_main_f = test_s2_bootstrap},
	{.test_id = "s2_duplicate", .test_main_f = test_s2_duplicate},
	{.test_id = "s2_reset_locally", .test_main_f = test_s2_reset_locally},
	{.test_id = "s2_lifeline_supervised", .test_main_f = test_s2_lifeline_supervised},
	{.test_id = "s2_lifeline_controller_restart",
	 .test_main_f = test_s2_lifeline_controller_restart},
	{.test_id = "s2_lifeline_unconfirmed", .test_main_f = test_s2_lifeline_unconfirmed},
	{.test_id = "s2_kex_checks", .test_main_f = test_s2_kex_checks},
	{.test_id = "s2_two_keys", .test_main_f = test_s2_two_keys},
	{.test_id = "s2_no_keys", .test_main_f = test_s2_no_keys},
	{.test_id = "s2_kex_set_echo", .test_main_f = test_s2_kex_set_echo},
	{.test_id = "s2_kex_set_reserved", .test_main_f = test_s2_kex_set_reserved},
	{.test_id = "s2_interrupts", .test_main_f = test_s2_interrupts},
	{.test_id = "s2_timers_kex_set", .test_main_f = test_s2_timers_kex_set},
	{.test_id = "s2_timers_echo", .test_main_f = test_s2_timers_echo},
	{.test_id = "s2_timers_short", .test_main_f = test_s2_timers_short},
	{.test_id = "s2_multicast", .test_main_f = test_s2_multicast},
	{.test_id = "s2_multicast_groups", .test_main_f = test_s2_multicast_groups},
	{.test_id = "s2_multicast_forget", .test_main_f = test_s2_multicast_forget},
	{.test_id = "s2_multicast_supervised_mos", .test_main_f = test_s2_multicast_supervised_mos},
	{.test_id = "s2_kex_wrong_class", .test_main_f = test_s2_kex_wrong_class},
	{.test_id = "s2_nls", .test_main_f = test_s2_nls},
	{.test_id = "s2_nls_supervised", .test_main_f = test_s2_nls_supervised},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_app_s2_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, app_s2_tests);
}
