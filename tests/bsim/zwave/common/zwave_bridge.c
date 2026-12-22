/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief The bridge: gives its device's Z-Wave radio to the test on device 0.
 *
 * Every device of a simulation runs the same image. Device 0 runs the tests; in the others
 * test_main() is the bridge, until the simulation ends with device 0.
 */

/* For the "uint" of the BabbleSim headers. */
#define _DEFAULT_SOURCE
#include <sys/types.h>
#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include <bs_pc_backchannel.h>
#include <bs_tracing.h>
#include <bsim_args_runner.h>
#include <sl_rail.h>

#include "bridge_msg.h"

/** RAIL channel of R2 in the EU plan. */
#define EU_R2_RAIL_CHANNEL 1
/** Beam tag, first byte of a beam fragment (G.9959 clause 8.1.3.10). */
#define BEAM_TAG           0x55
/** Preamble of a beam fragment, in bits: 20 bytes. */
#define BEAM_PREAMBLE_BITS 160
/** Air time of a beam fragment at 40 kbit/s: preamble, start of frame and 3 bytes. */
#define BEAM_FRAGMENT_US   4800

/** The radio of this device. */
static const struct device *const radio = DEVICE_DT_GET(DT_CHOSEN(zephyr_zwave_radio));

/** The link to the test. */
static struct bridge_link link;

/** The driver's RAIL handle. */
static sl_rail_handle_t rail;

/** The library's function; see common.cmake. */
sl_rail_status_t __real_sl_rail_init(sl_rail_handle_t *handle, const sl_rail_config_t *config,
				     sl_rail_init_complete_callback_t cb);

/** Keep a copy of the driver's RAIL handle. */
sl_rail_status_t __wrap_sl_rail_init(sl_rail_handle_t *handle, const sl_rail_config_t *config,
				     sl_rail_init_complete_callback_t cb)
{
	sl_rail_status_t status = __real_sl_rail_init(handle, config, cb);

	rail = *handle;

	return status;
}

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

/** Send a beam: the same fragment, back to back, with RAIL's repeated transmissions. */
static int bridge_beam(const struct zwave_radio_beam *beam, uint32_t duration_ms)
{
	const uint8_t fragment[] = {BEAM_TAG, beam->node_id, beam->home_id_hash};
	const uint32_t count = duration_ms * USEC_PER_MSEC / BEAM_FRAGMENT_US;
	const sl_rail_tx_repeat_config_t repeat = {.iterations = count - 1};
	int ret = -EIO;

	/* Also takes the RAIL state to idle; the start below restores the driver's. */
	(void)zwave_radio_stop(radio);
	if (sl_rail_write_tx_fifo(rail, fragment, sizeof(fragment), true) == sizeof(fragment) &&
	    sl_rail_set_tx_alt_preamble_length(rail, BEAM_PREAMBLE_BITS) ==
		    SL_RAIL_STATUS_NO_ERROR &&
	    sl_rail_set_next_tx_repeat(rail, &repeat) == SL_RAIL_STATUS_NO_ERROR &&
	    sl_rail_start_tx(rail, EU_R2_RAIL_CHANNEL,
			     SL_RAIL_TX_OPTION_REMOVE_CRC | SL_RAIL_TX_OPTION_RESEND |
				     SL_RAIL_TX_OPTION_ALT_PREAMBLE_LEN,
			     NULL) == SL_RAIL_STATUS_NO_ERROR) {
		k_msleep(duration_ms);
		ret = 0;
	}
	(void)zwave_radio_stop(radio);

	return zwave_radio_start(radio, bridge_rx, NULL) == 0 ? ret : -EIO;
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
		return zwave_radio_tx(radio, msg->channel, msg->rate, msg->psdu, msg->len,
				      msg->arg);
	case BRIDGE_RECEIVE_BEAM:
		return zwave_radio_receive_beam(radio, msg->arg, beam);
	case BRIDGE_BEAM:
		return bridge_beam(&msg->beam, msg->arg);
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

/** Run the tests on device 0, the bridge on the others. */
void test_main(void)
{
	if (get_device_nbr() != BRIDGE_TEST_DEV) {
		bridge_run();
	}
	ztest_run_all(NULL, false, 1, 1);
	ztest_verify_all_test_suites_ran();
}
