/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief The bridge: gives its device's Z-Wave radio to the test on device 0.
 *
 * Every device of a simulation runs the same image. Device 0 runs a test; the others run the
 * test "bridge", until the simulation ends with device 0.
 */

/* For the "uint" of the BabbleSim headers. */
#define _DEFAULT_SOURCE
#include <sys/types.h>
#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#include <bs_pc_backchannel.h>
#include <bs_tracing.h>
#include <bsim_args_runner.h>

#include "sl_rail_model.h"
#include "bridge_msg.h"
#include "zwave_bridge.h"
#include "zwave_test.h"

/** The radio of this device. */
static const struct device *const radio = DEVICE_DT_GET(DT_CHOSEN(zephyr_zwave_radio));

/** The link to the test. */
static struct bridge_link link;

void bridge_open(struct bridge_link *links, unsigned int first_dev, unsigned int n)
{
	unsigned int devs[n], chans[n];
	unsigned int *ids;

	for (unsigned int i = 0; i < n; i++) {
		devs[i] = first_dev + i;
		chans[i] = 0;
	}
	ids = bs_open_back_channel(get_device_nbr(), devs, chans, n);
	if (ids == NULL) {
		bs_trace_error_line("Cannot open the back channels\n");
	}
	for (unsigned int i = 0; i < n; i++) {
		links[i].chan = ids[i];
	}
}

void bridge_send(const struct bridge_link *l, struct bridge_msg *msg)
{
	msg->sent = k_uptime_ticks();
	bs_bc_send_msg(l->chan, (uint8_t *)msg, sizeof(*msg));
}

const struct bridge_msg *bridge_receive(struct bridge_link *l)
{
	if (!l->pending) {
		if (bs_bc_is_msg_received(l->chan) <= 0) {
			return NULL;
		}
		bs_bc_receive_msg(l->chan, (uint8_t *)&l->msg, sizeof(l->msg));
		l->pending = true;
	}
	if (k_uptime_ticks() < l->msg.sent + k_us_to_ticks_ceil64(BRIDGE_LATENCY_US)) {
		return NULL;
	}
	l->pending = false;

	return &l->msg;
}

/** Forward a received frame to the test. */
static void bridge_rx(const struct device *dev, const struct zwave_radio_rx_frame *frame,
		      void *user_data)
{
	struct bridge_msg msg = {
		.type = BRIDGE_RX,
		.channel = frame->channel,
		.rate = frame->rate,
		.rssi_dbm = frame->rssi_dbm,
		.len = frame->len,
	};

	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	memcpy(msg.psdu, frame->psdu, frame->len);
	bridge_send(&link, &msg);
}

/** Do what a message asks. */
static int bridge_handle(const struct bridge_msg *msg, struct zwave_radio_beam *beam)
{
	switch (msg->type) {
	case BRIDGE_SET_REGION:
		return zwave_radio_set_region(radio, msg->arg);
	case BRIDGE_SET_TX_POWER:
		return zwave_radio_set_tx_power(radio, msg->arg);
	case BRIDGE_START:
		return zwave_radio_start(radio, bridge_rx, NULL);
	case BRIDGE_STOP:
		return zwave_radio_stop(radio);
	case BRIDGE_TX:
		if (msg->bad_fcs) {
			sl_rail_model_corrupt_fcs();
		}
		return zwave_radio_tx(radio, msg->channel, msg->rate, msg->psdu, msg->len,
				      msg->arg);
	case BRIDGE_RECEIVE_BEAM:
		return zwave_radio_receive_beam(radio, msg->arg, beam);
	case BRIDGE_BEAM:
		return zwave_radio_tx_beam(radio, msg->channel, &msg->beam, msg->arg);
	default:
		return -ENOTSUP;
	}
}

/** Serve the test until the simulation ends. */
static void bridge_run(void)
{
	bridge_open(&link, BRIDGE_TEST_DEV, 1);

	while (true) {
		const struct bridge_msg *msg = bridge_receive(&link);
		struct bridge_msg result = {.type = BRIDGE_RESULT};

		if (msg == NULL) {
			k_usleep(BRIDGE_POLL_US);
			continue;
		}
		result.arg = bridge_handle(msg, &result.beam);
		bridge_send(&link, &result);
	}
}

/** Be a bridge until the simulation ends, which is no failure of this device. */
static void bridge_main(void)
{
	TEST_PASS("bridge");
	bridge_run();
}

static const struct bst_test_instance bridge_tests[] = {
	{.test_id = "bridge", .test_main_f = bridge_main},
	BSTEST_END_MARKER,
};

struct bst_test_list *zwave_bridge_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, bridge_tests);
}
