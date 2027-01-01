/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Tests of the zwave_radio shell command on simulated radio A, with B as its peer.
 */

#include <string.h>
#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell_dummy.h>
#include "zwave_test.h"

/** The peer of the shell's radio. */
static const struct device *const b = DEVICE_DT_GET(DT_NODELABEL(radio_b));

/** The shell's radio. */
static const struct device *const a = DEVICE_DT_GET(DT_NODELABEL(radio_a));

/** EU channel F1, the R3 channel (5005 Table 3.1). */
#define EU_CH_R3 0

/** How long a frame may take to arrive and be printed. */
#define RX_WAIT K_MSEC(100)

/** How long the shell may take to start, in microseconds. */
#define SHELL_UP_WAIT_US (USEC_PER_SEC)

/** Given when B receives a frame. */
static K_SEM_DEFINE(b_rx_sem, 0, 1);

/** Length of the last frame B received. */
static uint8_t b_rx_len;

/** Record B's frame. */
static void b_rx(const struct device *dev, const struct zwave_radio_rx_frame *frame,
		 void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	b_rx_len = frame->len;
	k_sem_give(&b_rx_sem);
}

/**
 * @brief Run a shell command on the dummy backend.
 *
 * @param cmd The command line.
 * @return Its return value.
 */
static int run(const char *cmd)
{
	const struct shell *sh = shell_backend_dummy_get_ptr();

	shell_backend_dummy_clear_output(sh);

	return shell_execute_cmd(sh, cmd);
}

/** The shell is up, so that prints from other threads reach it. */
static void setup(void)
{
	TEST_ASSERT(
		WAIT_FOR(shell_ready(shell_backend_dummy_get_ptr()), SHELL_UP_WAIT_US, k_msleep(1)),
		"WAIT_FOR(...) is false");
}

/** Both radios stopped on the EU plan. */
static void before(void)
{
	int err;
	setup();
	zwave_radio_stop(a);
	zwave_radio_stop(b);
	err = zwave_radio_set_region(a, ZWAVE_RADIO_REGION_EU);
	TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
	err = zwave_radio_set_region(b, ZWAVE_RADIO_REGION_EU);
	TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
	k_sem_reset(&b_rx_sem);
}

/** tx sends the PSDU given in hex; bad arguments are refused. */
static void test_shell_tx(void)
{
	int err;
	TEST_START("shell_tx");
	before();

	static const uint8_t psdu[] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x0a};

	err = zwave_radio_start(b, b_rx, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	TEST_ASSERT(run("zwave_radio rx on") == 0, "run(\"zwave_radio rx on\") is not 0");
	TEST_ASSERT(run("zwave_radio tx 1 r2 010203040506070a") == 0,
		    "run(\"zwave_radio tx 1 r2 010203040506070a\") is not 0");
	err = k_sem_take(&b_rx_sem, RX_WAIT);
	TEST_ASSERT(err == 0, "k_sem_take failed (err %d)", err);
	TEST_ASSERT(b_rx_len == sizeof(psdu), "b_rx_len is %lld, not sizeof(psdu)",
		    (long long)(b_rx_len));

	TEST_ASSERT(run("zwave_radio tx 0 r1 0102") == -EINVAL, "EU F1 has no R1");
	TEST_ASSERT(run("zwave_radio tx 0 r9 0102") == -EINVAL,
		    "run(\"zwave_radio tx 0 r9 0102\") is not -EINVAL");
	TEST_ASSERT(run("zwave_radio region xx") == -EINVAL,
		    "run(\"zwave_radio region xx\") is not -EINVAL");

	ZWAVE_TEST_PASS_AND_EXIT("shell_tx");
}

/** rx on prints every received frame with its channel, rate and RSSI. */
static void test_shell_rx_print(void)
{
	int err;
	TEST_START("shell_rx_print");
	before();

	static const uint8_t psdu[] = {0xc0, 0xff, 0xee, 0x01, 0x41, 0x01, 0x0d, 0x0a};
	const struct shell *sh = shell_backend_dummy_get_ptr();
	size_t size;
	const char *out;

	TEST_ASSERT(run("zwave_radio rx on") == 0, "run(\"zwave_radio rx on\") is not 0");
	err = zwave_radio_start(b, b_rx, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	shell_backend_dummy_clear_output(sh);
	err = zwave_radio_tx(b, EU_CH_R3, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu), 0);
	TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
	k_sleep(RX_WAIT);

	out = shell_backend_dummy_get_output(sh, &size);
	TEST_ASSERT(strstr(out, "rx ch0 r3 -50 dBm 8: c0 ff ee 01 41 01 0d 0a") != NULL, "got: %s",
		    out);

	TEST_ASSERT(run("zwave_radio rx off") == 0, "run(\"zwave_radio rx off\") is not 0");
	err = zwave_radio_tx(b, EU_CH_R3, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu), 0);
	TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
	k_sleep(RX_WAIT);
	out = shell_backend_dummy_get_output(sh, &size);
	TEST_ASSERT(strstr(out, "rx ch") == NULL, "printed after rx off: %s", out);

	ZWAVE_TEST_PASS_AND_EXIT("shell_rx_print");
}

/** rx quiet prints nothing; count tells how many frames came since the last time. */
static void test_shell_count(void)
{
	int err;
	TEST_START("shell_count");
	before();

	static const uint8_t psdu[] = {0xc0, 0xff, 0xee, 0x01, 0x41, 0x01, 0x0d, 0x0a};
	const struct shell *sh = shell_backend_dummy_get_ptr();
	size_t size;
	const char *out;

	TEST_ASSERT(run("zwave_radio count") == 0, "run(\"zwave_radio count\") is not 0");
	TEST_ASSERT(run("zwave_radio rx quiet") == 0, "run(\"zwave_radio rx quiet\") is not 0");
	err = zwave_radio_start(b, b_rx, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	for (int i = 0; i < 3; i++) {
		err = zwave_radio_tx(b, EU_CH_R3, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu), 0);
		TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
	}
	k_sleep(RX_WAIT);
	out = shell_backend_dummy_get_output(sh, &size);
	TEST_ASSERT(strstr(out, "rx ch") == NULL, "printed: %s", out);

	TEST_ASSERT(run("zwave_radio count") == 0, "run(\"zwave_radio count\") is not 0");
	TEST_ASSERT(strstr(shell_backend_dummy_get_output(sh, &size), "3 frames") != NULL,
		    "strstr(...) is NULL");
	TEST_ASSERT(run("zwave_radio count") == 0, "run(\"zwave_radio count\") is not 0");
	TEST_ASSERT(strstr(shell_backend_dummy_get_output(sh, &size), "0 frames") != NULL,
		    "strstr(...) is NULL");

	ZWAVE_TEST_PASS_AND_EXIT("shell_count");
}

/** stream refuses bad arguments and a started radio. What it sends is not simulated. */
static void test_shell_stream(void)
{
	TEST_START("shell_stream");
	before();

	TEST_ASSERT(run("zwave_radio stream 0 r3 noise") == -EINVAL,
		    "run(\"zwave_radio stream 0 r3 noise\") is not -EINVAL");
	TEST_ASSERT(run("zwave_radio stream 0 r1 carrier") == -EINVAL, "EU F1 has no R1");
	TEST_ASSERT(run("zwave_radio stream 3 r3 carrier") == -EINVAL,
		    "run(\"zwave_radio stream 3 r3 carrier\") is not -EINVAL");
	TEST_ASSERT(run("zwave_radio rx quiet") == 0, "run(\"zwave_radio rx quiet\") is not 0");
	TEST_ASSERT(run("zwave_radio stream 0 r3 carrier") == -EBUSY,
		    "run(\"zwave_radio stream 0 r3 carrier\") is not -EBUSY");

	ZWAVE_TEST_PASS_AND_EXIT("shell_stream");
}

static const struct bst_test_instance shell_tests[] = {
	{.test_id = "shell_tx", .test_main_f = test_shell_tx},
	{.test_id = "shell_rx_print", .test_main_f = test_shell_rx_print},
	{.test_id = "shell_count", .test_main_f = test_shell_count},
	{.test_id = "shell_stream", .test_main_f = test_shell_stream},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_shell_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, shell_tests);
}
