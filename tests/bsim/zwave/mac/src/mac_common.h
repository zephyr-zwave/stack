/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief What the tests of mac*.c share.
 */

#ifndef ZWAVE_TESTS_BSIM_MAC_COMMON_H_
#define ZWAVE_TESTS_BSIM_MAC_COMMON_H_

#include <string.h>
#include <zephyr/kernel.h>
#include "zwave_test.h"
#include <zephyr/zwave/mac.h>
#include "zwave_radio_remote.h"

/** HomeID of A and B. */
#define HOME_ID 0xC0FFEE01

/** A HomeID of another domain. */
#define OTHER_HOME_ID 0xDEADBEEF

/** NodeID of A. */
#define NODE_A 1

/** NodeID of B. */
#define NODE_B 2

/** NodeID no node has. */
#define NODE_NONE 3

/** EU channel F2, the R1/R2 channel (5005 Table 3.1). */
#define EU_CH_R1_R2 1

/** Sequence number of the test frames. */
#define SEQ 5

/** Sequence number that is not @ref SEQ. */
#define OTHER_SEQ 6

/** aMacMaxRetransmitDelay, in ms. */
#define MAX_RETRANSMIT_DELAY_MS 40

/** aMacMinAckWaitDuration at R2, rounded up, in ms: 1 ms + 248 bits at 40 kbit/s. */
#define ACK_WAIT_R2_MS 8

/** Air time of the retransmitted frame, rounded up, in ms: 31 bytes at 40 kbit/s. */
#define FRAME_MS 7

/** Scheduling slack allowed on measured gaps, in ms. */
#define SLACK_MS 5

/** How long the medium may take to settle after a send. */
#define SETTLE K_MSEC(50)

/** Most frames recorded per test. */
#define MAX_LOG 16

/** A beam without a HomeID hash. */
#define NO_HOME_ID_HASH 0x55

static const struct device *const radio_a = DEVICE_DT_GET(DT_NODELABEL(radio_a));

static const struct device *const radio_b = DEVICE_DT_GET(DT_NODELABEL(radio_b));

static const struct device *const radio_c = DEVICE_DT_GET(DT_NODELABEL(radio_c));

/** MAC of node A. */
extern struct zwave_mac mac_a;

/** MAC of node B. */
extern struct zwave_mac mac_b;

/** How radio C answers A's frames that ask for an ACK. */
enum c_mode {
	/** Stay silent. */
	C_SILENT,
	/** ACK with sequence number 0, as legacy nodes may (G.9959 clause 8.1.3.3.7). */
	C_ACK_SEQ0,
	/** ACK with the wrong sequence number. */
	C_ACK_WRONG_SEQ,
	/** ACK from another domain. */
	C_ACK_WRONG_HOME,
	/** A frame of header type @ref c_ack_type instead of an ACK. */
	C_ACK_TYPE,
	/** ACK with a wrong FCS. */
	C_ACK_BAD_FCS,
	/** ACK late: after the ACK wait, during A's backoff (errata 5004 clause 3.3). */
	C_ACK_LATE,
};

/** Current behaviour of radio C. */
extern enum c_mode c_mode;

/** Header type of the answer of @ref C_ACK_TYPE. */
extern uint8_t c_ack_type;

/** A frame seen by radio C. */
struct logged {
	/** When it arrived, in ms. */
	int64_t time_ms;
	/** Its decoded MHR; payload pointers are not kept. */
	struct zwave_mac_frame f;
	/** Received signal strength. */
	int8_t rssi_dbm;
};

/** Whether radio C is on a plan with channel configuration 3. */
extern bool c_ch3;

/** Frames seen by radio C, in order. */
extern struct logged c_log[MAX_LOG];

/** Entries in @ref c_log. */
extern size_t c_log_len;

/** Frames delivered to B's MAC callback; payloads are in @ref b_payload. */
extern struct zwave_mac_frame b_rx[MAX_LOG];

/** Copies of the payloads in @ref b_rx. */
extern uint8_t b_payload[MAX_LOG][ZWAVE_RADIO_MAX_FRAME_SIZE];

/** Entries in @ref b_rx. */
extern size_t b_rx_len;

/** Delayed ACK of @ref C_ACK_LATE. */
extern struct k_work_delayable late_ack;

/** The ACK @ref late_ack sends. */
extern uint8_t late_ack_psdu[ZWAVE_RADIO_MAX_FRAME_SIZE];

/** Length of @ref late_ack_psdu. */
extern int late_ack_len;

/** Send the late ACK. */
void late_ack_fn(struct k_work *work);

/** Radio C: record the frame and answer A according to @ref c_mode. */
void c_rx(const struct device *dev, const struct zwave_radio_rx_frame *rx, void *user);

/** B's MAC callback: record the frame. */
void b_cb(struct zwave_mac *mac, const struct zwave_mac_frame *f, void *user_data);

/**
 * @brief Send from A and let the medium settle.
 *
 * @param tx The request; @c channel, @c rate and @c seq are filled in when zero.
 * @return The result of @ref zwave_mac_send.
 */
int send_a(struct zwave_mac_tx tx);

/** Both MACs started on the EU plan in one domain; C listening and silent; logs empty. */
void before(void);

/** Move all three to a plan with channel configuration 3. */
void use_ch3(enum zwave_radio_region region);

/** Stop the MACs, whose work must not outlive a test. */
void after(void);

#endif /* ZWAVE_TESTS_BSIM_MAC_COMMON_H_ */
