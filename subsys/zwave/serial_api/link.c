/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave Serial API framing: checksums, ACKs and retransmissions (5023 chapter 3).
 *
 * One thread does all the UART's work, so that an ACK never lands inside a data frame.
 */

#include <errno.h>
#include <string.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/ring_buffer.h>

#include "link.h"

LOG_MODULE_REGISTER(zwave_serial_api, CONFIG_ZWAVE_SERIAL_API_LOG_LEVEL);

/** First byte of a data frame. */
#define SOF 0x01
/** Frame received. */
#define ACK 0x06
/** Frame received with a bad checksum. */
#define NAK 0x15
/** Frame dropped, for the receiver was waiting for an ACK. */
#define CAN 0x18

/** Checksum of no bytes. */
#define CHECKSUM_INIT 0xFF
/** What Length counts beside the payload: itself, Type and Command identifier. */
#define LENGTH_EXTRA  3

/** Unit of the timeouts that a host sets, in ms. */
#define TICK_MS          10
/** Longest reception after SOF (5023 clause 3.4.4), in ticks. */
#define RX_TIMEOUT       150
/** Time to wait for an ACK (5023 clause 3.4.1), in ticks. */
#define ACK_TIMEOUT      160
/** Most retransmissions of a frame (5023 clause 3.4.2). */
#define RETRANSMISSIONS  3
/** Time before retransmission n, from 0 (5023 clause 3.4.2). */
#define RETRY_BACKOFF(n) K_MSEC(100 + (n) * 1000)

/** Bytes from the host that wait for the thread: a whole frame, which it may send at once. */
#define RX_RING_SIZE  (SAPI_MAX_PAYLOAD + 5)
/** Bytes to take from the UART at once. */
#define RX_CHUNK_SIZE 16

/** Which byte of a frame is next. */
enum rx_state {
	RX_SOF,
	RX_LENGTH,
	/** Type, Command identifier and payload. */
	RX_DATA,
	RX_CHECKSUM,
};

/** What the frame to the host is waiting for. */
enum tx_state {
	/** Nothing: there is none. */
	TX_IDLE,
	/** ACK, NAK, CAN or none of them. */
	TX_WAIT_ACK,
	/** The time to send it again. */
	TX_BACKOFF,
};

static const struct device *uart;

/** Timeouts in force, in ticks. */
static uint8_t rx_timeout = RX_TIMEOUT;
static uint8_t ack_timeout = ACK_TIMEOUT;

RING_BUF_DECLARE(rx_ring, RX_RING_SIZE);
/** There are bytes in @c rx_ring or frames in @c tx_queue. */
static K_SEM_DEFINE(wake, 0, 1);

/** Frames for the host. */
K_MSGQ_DEFINE_STATIC(tx_queue, sizeof(struct sapi_frame), CONFIG_ZWAVE_SERIAL_API_TX_QUEUE_SIZE, 1);
/** Frames from the host. */
K_MSGQ_DEFINE_STATIC(rx_queue, sizeof(struct sapi_frame), CONFIG_ZWAVE_SERIAL_API_RX_QUEUE_SIZE, 1);

/** The frame being received. */
static struct {
	enum rx_state state;
	/** When to give it up. */
	k_timepoint_t end;
	uint8_t checksum;
	/** Bytes until the checksum. */
	uint8_t left;
	/** Bytes of Type, Command identifier and payload so far. */
	uint8_t count;
	struct sapi_frame frame;
} rx;

/** The frame being sent. */
static struct {
	enum tx_state state;
	/** When @c state ends. */
	k_timepoint_t end;
	/** Retransmissions so far. */
	int tries;
	struct sapi_frame frame;
} tx;

/** Take bytes from the UART. Those that do not fit are lost, and the checksum tells. */
static void uart_isr(const struct device *dev, void *user_data)
{
	uint8_t buf[RX_CHUNK_SIZE];
	int len;

	ARG_UNUSED(user_data);

	uart_irq_update(dev);
	while (uart_irq_rx_ready(dev) > 0) {
		len = uart_fifo_read(dev, buf, sizeof(buf));
		if (len <= 0) {
			break;
		}
		(void)ring_buf_put(&rx_ring, buf, len);
	}
	k_sem_give(&wake);
}

/** Send bytes and return their checksum. */
static uint8_t put(const uint8_t *data, size_t len)
{
	uint8_t checksum = 0;

	/* shortcut: polled, so other threads below this one wait; use the TX interrupt if it hurts.
	 */
	for (size_t i = 0; i < len; i++) {
		uart_poll_out(uart, data[i]);
		checksum ^= data[i];
	}

	return checksum;
}

/** Send the frame in @c tx. */
static void tx_send(void)
{
	const uint8_t head[] = {tx.frame.len + LENGTH_EXTRA, tx.frame.type, tx.frame.id};
	uint8_t checksum = CHECKSUM_INIT;

	uart_poll_out(uart, SOF);
	checksum ^= put(head, sizeof(head));
	checksum ^= put(tx.frame.payload, tx.frame.len);
	uart_poll_out(uart, checksum);
	tx.state = TX_WAIT_ACK;
	tx.end = sys_timepoint_calc(K_MSEC(ack_timeout * TICK_MS));
}

/** The host did not take the frame. */
static void tx_failed(void)
{
	if (tx.tries == RETRANSMISSIONS) {
		LOG_WRN("the host did not take frame 0x%02x", tx.frame.id);
		tx.state = TX_IDLE;
		return;
	}
	tx.state = TX_BACKOFF;
	tx.end = sys_timepoint_calc(RETRY_BACKOFF(tx.tries));
	tx.tries++;
}

/** Send what is due. */
static void tx_run(void)
{
	if (tx.state == TX_WAIT_ACK && sys_timepoint_expired(tx.end)) {
		tx_failed();
	}
	if (tx.state == TX_BACKOFF && sys_timepoint_expired(tx.end)) {
		tx_send();
	}
	if (tx.state == TX_IDLE && k_msgq_get(&tx_queue, &tx.frame, K_NO_WAIT) == 0) {
		tx.tries = 0;
		tx_send();
	}
}

/** Answer a complete frame and queue it. */
static void rx_done(uint8_t checksum)
{
	uint8_t answer = ACK;

	rx.state = RX_SOF;
	if (checksum != rx.checksum) {
		answer = NAK;
	} else if (tx.state == TX_WAIT_ACK) {
		/* Both sides sent at once (5023 clause 3.4.3). */
		answer = CAN;
	} else if (rx.count > 2 + SAPI_MAX_PAYLOAD) {
		LOG_WRN("frame 0x%02x is too long", rx.frame.id);
	} else if (rx.frame.type == SAPI_REQUEST && rx.frame.id == SAPI_ABORT) {
		sapi_abort();
	} else if (rx.frame.type == SAPI_REQUEST) {
		rx.frame.len = rx.count - 2;
		if (k_msgq_put(&rx_queue, &rx.frame, K_NO_WAIT) != 0) {
			/* The host will send it again. */
			answer = CAN;
		}
	}
	uart_poll_out(uart, answer);
}

/** Handle a byte from the host. */
static void rx_byte(uint8_t byte)
{
	switch (rx.state) {
	case RX_SOF:
		if (byte == SOF) {
			rx.state = RX_LENGTH;
			rx.end = sys_timepoint_calc(K_MSEC(rx_timeout * TICK_MS));
		} else if (byte == ACK && tx.state == TX_WAIT_ACK) {
			tx.state = TX_IDLE;
		} else if ((byte == NAK || byte == CAN) && tx.state == TX_WAIT_ACK) {
			tx_failed();
		}
		break;
	case RX_LENGTH:
		if (byte < LENGTH_EXTRA) {
			rx.state = RX_SOF;
			break;
		}
		rx.state = RX_DATA;
		rx.checksum = CHECKSUM_INIT ^ byte;
		rx.left = byte - 1;
		rx.count = 0;
		break;
	case RX_DATA:
		if (rx.count == 0) {
			rx.frame.type = byte;
		} else if (rx.count == 1) {
			rx.frame.id = byte;
		} else if (rx.count - 2 < SAPI_MAX_PAYLOAD) {
			rx.frame.payload[rx.count - 2] = byte;
		}
		rx.count++;
		rx.checksum ^= byte;
		if (--rx.left == 0) {
			rx.state = RX_CHECKSUM;
		}
		break;
	case RX_CHECKSUM:
		rx_done(byte);
		break;
	}
}

/** The UART's thread. */
static void link_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		k_timepoint_t next = sys_timepoint_calc(K_FOREVER);
		uint8_t byte = 0; /* GCC 13 cannot tell that ring_buf_get() sets it */

		if (rx.state != RX_SOF) {
			next = rx.end;
		}
		if (tx.state != TX_IDLE && sys_timepoint_cmp(tx.end, next) < 0) {
			next = tx.end;
		}
		(void)k_sem_take(&wake, sys_timepoint_timeout(next));

		while (ring_buf_get(&rx_ring, &byte, sizeof(byte)) != 0) {
			rx_byte(byte);
		}
		if (rx.state != RX_SOF && sys_timepoint_expired(rx.end)) {
			/* No NAK for an incomplete frame (5023 clause 3.4.4). */
			rx.state = RX_SOF;
		}
		tx_run();
	}
}

static K_THREAD_STACK_DEFINE(link_stack, CONFIG_ZWAVE_SERIAL_API_LINK_STACK_SIZE);
static struct k_thread link_thread_data;

int sapi_link_start(const struct device *dev)
{
	int ret;

	if (!device_is_ready(dev)) {
		return -ENODEV;
	}
	uart = dev;
	ret = uart_irq_callback_user_data_set(uart, uart_isr, NULL);
	if (ret != 0) {
		return ret;
	}
	k_thread_create(&link_thread_data, link_stack, K_THREAD_STACK_SIZEOF(link_stack),
			link_thread, NULL, NULL, NULL, CONFIG_ZWAVE_SERIAL_API_LINK_PRIORITY, 0,
			K_NO_WAIT);
	k_thread_name_set(&link_thread_data, "zwave_sapi_link");
	uart_irq_rx_enable(uart);

	return 0;
}

void sapi_link_set_timeouts(uint8_t *ack, uint8_t *frame)
{
	const uint8_t old_ack = ack_timeout;
	const uint8_t old_rx = rx_timeout;

	ack_timeout = *ack;
	rx_timeout = *frame;
	*ack = old_ack;
	*frame = old_rx;
}

void sapi_link_receive(struct sapi_frame *frame)
{
	(void)k_msgq_get(&rx_queue, frame, K_FOREVER);
}

void sapi_link_send(enum sapi_type type, uint8_t id, const uint8_t *payload, size_t len,
		    k_timeout_t timeout)
{
	struct sapi_frame frame = {.type = type, .id = id, .len = len};

	if (len > sizeof(frame.payload)) {
		LOG_ERR("frame 0x%02x of %zu bytes is too long", id, len);
		return;
	}
	memcpy(frame.payload, payload, len);
	if (k_msgq_put(&tx_queue, &frame, timeout) != 0) {
		LOG_WRN("too many frames for the host: 0x%02x dropped", id);
		return;
	}
	k_sem_give(&wake);
}
