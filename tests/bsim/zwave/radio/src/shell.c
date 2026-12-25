/*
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
#include <zephyr/ztest.h>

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
static void *setup(void)
{
	zassert_true(WAIT_FOR(shell_ready(shell_backend_dummy_get_ptr()), SHELL_UP_WAIT_US,
			      k_msleep(1)));

	return NULL;
}

/** Both radios stopped on the EU plan. */
static void before(void *fixture)
{
	ARG_UNUSED(fixture);

	zwave_radio_stop(a);
	zwave_radio_stop(b);
	zassert_ok(zwave_radio_set_region(a, ZWAVE_RADIO_REGION_EU));
	zassert_ok(zwave_radio_set_region(b, ZWAVE_RADIO_REGION_EU));
	k_sem_reset(&b_rx_sem);
}

/** tx sends the PSDU given in hex; bad arguments are refused. */
ZTEST(zwave_radio_shell, test_tx)
{
	static const uint8_t psdu[] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x0a};

	zassert_ok(zwave_radio_start(b, b_rx, NULL));
	zassert_ok(run("zwave_radio rx on"));
	zassert_ok(run("zwave_radio tx 1 r2 010203040506070a"));
	zassert_ok(k_sem_take(&b_rx_sem, RX_WAIT));
	zassert_equal(b_rx_len, sizeof(psdu));

	zassert_equal(run("zwave_radio tx 0 r1 0102"), -EINVAL, "EU F1 has no R1");
	zassert_equal(run("zwave_radio tx 0 r9 0102"), -EINVAL);
	zassert_equal(run("zwave_radio region xx"), -EINVAL);
}

/** rx on prints every received frame with its channel, rate and RSSI. */
ZTEST(zwave_radio_shell, test_rx_print)
{
	static const uint8_t psdu[] = {0xc0, 0xff, 0xee, 0x01, 0x41, 0x01, 0x0d, 0x0a};
	const struct shell *sh = shell_backend_dummy_get_ptr();
	size_t size;
	const char *out;

	zassert_ok(run("zwave_radio rx on"));
	zassert_ok(zwave_radio_start(b, b_rx, NULL));
	shell_backend_dummy_clear_output(sh);
	zassert_ok(zwave_radio_tx(b, EU_CH_R3, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu), 0));
	k_sleep(RX_WAIT);

	out = shell_backend_dummy_get_output(sh, &size);
	zassert_not_null(strstr(out, "rx ch0 r3 -50 dBm 8: c0 ff ee 01 41 01 0d 0a"), "got: %s",
			 out);

	zassert_ok(run("zwave_radio rx off"));
	zassert_ok(zwave_radio_tx(b, EU_CH_R3, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu), 0));
	k_sleep(RX_WAIT);
	out = shell_backend_dummy_get_output(sh, &size);
	zassert_is_null(strstr(out, "rx ch"), "printed after rx off: %s", out);
}

/** rx quiet prints nothing; count tells how many frames came since the last time. */
ZTEST(zwave_radio_shell, test_count)
{
	static const uint8_t psdu[] = {0xc0, 0xff, 0xee, 0x01, 0x41, 0x01, 0x0d, 0x0a};
	const struct shell *sh = shell_backend_dummy_get_ptr();
	size_t size;
	const char *out;

	zassert_ok(run("zwave_radio count"));
	zassert_ok(run("zwave_radio rx quiet"));
	zassert_ok(zwave_radio_start(b, b_rx, NULL));
	for (int i = 0; i < 3; i++) {
		zassert_ok(zwave_radio_tx(b, EU_CH_R3, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu), 0));
	}
	k_sleep(RX_WAIT);
	out = shell_backend_dummy_get_output(sh, &size);
	zassert_is_null(strstr(out, "rx ch"), "printed: %s", out);

	zassert_ok(run("zwave_radio count"));
	zassert_not_null(strstr(shell_backend_dummy_get_output(sh, &size), "3 frames"));
	zassert_ok(run("zwave_radio count"));
	zassert_not_null(strstr(shell_backend_dummy_get_output(sh, &size), "0 frames"));
}

/** stream refuses bad arguments and a started radio. What it sends is not simulated. */
ZTEST(zwave_radio_shell, test_stream)
{
	zassert_equal(run("zwave_radio stream 0 r3 noise"), -EINVAL);
	zassert_equal(run("zwave_radio stream 0 r1 carrier"), -EINVAL, "EU F1 has no R1");
	zassert_equal(run("zwave_radio stream 3 r3 carrier"), -EINVAL);
	zassert_ok(run("zwave_radio rx quiet"));
	zassert_equal(run("zwave_radio stream 0 r3 carrier"), -EBUSY);
}

ZTEST_SUITE(zwave_radio_shell, NULL, setup, before, NULL, NULL);
