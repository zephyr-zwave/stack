/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave Serial API: frames between the host and the module (5023 chapter 3).
 */

#ifndef ZWAVE_SERIAL_API_LINK_H_
#define ZWAVE_SERIAL_API_LINK_H_

#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/kernel.h>

/** Longest payload: a received Z-Wave frame's, whose own header outweighs what is added here. */
#define SAPI_MAX_PAYLOAD ZWAVE_RADIO_MAX_FRAME_SIZE

/** Command identifier of Send Data Abort, which does not wait for the command before it. */
#define SAPI_ABORT 0x16

/** Data frame types (5023 clause 3.2). */
enum sapi_type {
	/** A command from the host, or a callback or unsolicited frame to it. */
	SAPI_REQUEST = 0x00,
	/** The answer to a command. */
	SAPI_RESPONSE = 0x01,
};

/** A data frame, without what frames it. */
struct sapi_frame {
	/** An enum sapi_type. */
	uint8_t type;
	/** Command identifier. */
	uint8_t id;
	/** Length of @ref payload. */
	uint8_t len;
	/** Command payload. */
	uint8_t payload[SAPI_MAX_PAYLOAD];
};

/**
 * @brief Start receiving from the host.
 *
 * @param uart The UART.
 * @return 0, or an error of the UART.
 */
int sapi_link_start(const struct device *uart);

/**
 * @brief Set how long to wait for the host, in units of 10 ms (5023 clause 4.3.7).
 *
 * @param ack For an ACK; the time so far is returned here.
 * @param frame For the rest of a frame; the same.
 */
void sapi_link_set_timeouts(uint8_t *ack, uint8_t *frame);

/** Called in the UART's thread when the host sends @ref SAPI_ABORT. */
void sapi_abort(void);

/** Wait for the next frame from the host, which has its ACK already. */
void sapi_link_receive(struct sapi_frame *frame);

/**
 * @brief Queue a frame for the host.
 *
 * @param type Its type.
 * @param id Command identifier.
 * @param payload Command payload.
 * @param len Its length; a frame of more than @ref SAPI_MAX_PAYLOAD is dropped.
 * @param timeout How long to wait for room in the queue, after which the frame is dropped.
 */
void sapi_link_send(enum sapi_type type, uint8_t id, const uint8_t *payload, size_t len,
		    k_timeout_t timeout);

#endif /* ZWAVE_SERIAL_API_LINK_H_ */
