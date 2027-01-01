/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Messages between a remote radio and its bridge.
 *
 * One device runs the test. Each radio that is not its own is on another device, whose
 * bridge calls the driver as the messages ask and sends back what it returns and receives.
 *
 * Back channels deliver at once in wall-clock time, while the clocks of the devices may be up
 * to the PHY's resynchronization offset apart (-mro, 500 us in the scripts). To keep a run
 * repeatable, a message takes effect @ref BRIDGE_LATENCY_US after it was sent, in simulated
 * time: longer than that offset, so that it has always arrived by then.
 */

#ifndef ZWAVE_TESTS_BSIM_BRIDGE_MSG_H_
#define ZWAVE_TESTS_BSIM_BRIDGE_MSG_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/kernel.h>

/** Time between sending a message and its effect. */
#define BRIDGE_LATENCY_US 1000
/** How often a device looks for messages; with that offset, less than @ref BRIDGE_LATENCY_US. */
#define BRIDGE_POLL_US    400
/** Device number of the test. */
#define BRIDGE_TEST_DEV   0

/** What a message asks for or reports. */
enum bridge_msg_type {
	/** zwave_radio_set_region(); region in @c arg. */
	BRIDGE_SET_REGION,
	/** zwave_radio_set_tx_power(); dBm in @c arg. */
	BRIDGE_SET_TX_POWER,
	/** zwave_radio_start(). */
	BRIDGE_START,
	/** zwave_radio_stop(). */
	BRIDGE_STOP,
	/** zwave_radio_tx(); flags in @c arg. */
	BRIDGE_TX,
	/** zwave_radio_receive_beam(); NodeID in @c arg. */
	BRIDGE_RECEIVE_BEAM,
	/** zwave_radio_tx_beam(); @c beam, @c channel, and milliseconds in @c arg. */
	BRIDGE_BEAM,
	/** From the bridge: a request is done; its return value in @c arg. */
	BRIDGE_RESULT,
	/** From the bridge: a received frame. */
	BRIDGE_RX,
};

/** A message. */
struct bridge_msg {
	/** Uptime at which it was sent, in ticks. */
	int64_t sent;
	/** A @ref bridge_msg_type. */
	uint32_t type;
	/** Argument or return value. */
	int32_t arg;
	/** Channel of the frame or beam. */
	uint8_t channel;
	/** Data rate of the frame. */
	uint8_t rate;
	/** Signal strength of the frame. */
	int8_t rssi_dbm;
	/** Send the frame with a wrong FCS. */
	bool bad_fcs;
	/** Length of @ref psdu. */
	uint8_t len;
	/** The frame. */
	uint8_t psdu[ZWAVE_RADIO_MAX_FRAME_SIZE];
	/** The beam. */
	struct zwave_radio_beam beam;
};

/** A back channel and the message waiting for its time. */
struct bridge_link {
	/** Back channel identifier. */
	unsigned int chan;
	/** Whether @ref msg waits. */
	bool pending;
	/** The next message. */
	struct bridge_msg msg;
};

/**
 * @brief Open the back channels to @p n devices; blocks until they open theirs.
 *
 * @param links Filled in, one per device.
 * @param first_dev Number of the first device; the others follow it.
 * @param n Number of devices.
 */
void bridge_open(struct bridge_link *links, unsigned int first_dev, unsigned int n);

/** @brief Send @p msg now. */
void bridge_send(const struct bridge_link *link, struct bridge_msg *msg);

/**
 * @brief Take the next message whose time has come.
 *
 * @return The message, valid until the next call, or NULL.
 */
const struct bridge_msg *bridge_receive(struct bridge_link *link);

#endif /* ZWAVE_TESTS_BSIM_BRIDGE_MSG_H_ */
