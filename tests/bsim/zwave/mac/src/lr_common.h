/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief What the tests of lr*.c share.
 */

#ifndef ZWAVE_TESTS_BSIM_LR_COMMON_H_
#define ZWAVE_TESTS_BSIM_LR_COMMON_H_

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include "zwave_test.h"
#include <zephyr/zwave/mac.h>
#include "zwave_radio_remote.h"

/** HomeID of A and B. */
#define HOME_ID 0xC0FFEE01

/** NodeID of B. */
#define NODE_B 0x123

/** NodeID no node has. */
#define NODE_NONE 0x124

/** Channels in B's and C's plan. */
#define CHANNELS 2

/** Sequence number of the test frames: more than classic frames can have. */
#define SEQ 0xA5

/** Scheduling slack allowed, in ms. */
#define SLACK_MS 5

/** How long the medium may take to settle after a send. */
#define SETTLE K_MSEC(50)

/** Most frames recorded per test. */
#define MAX_LOG 16

/** Byte of the MPDU with the length. */
#define OFF_LEN 7

static const struct device *const radio_a = DEVICE_DT_GET(DT_NODELABEL(radio_a));

static const struct device *const radio_b = DEVICE_DT_GET(DT_NODELABEL(radio_b));

static const struct device *const radio_c = DEVICE_DT_GET(DT_NODELABEL(radio_c));

/** No Operation, the payload of most tests of 5007. */
static const uint8_t nop[] = {0x00};

/** MAC of the controller. */
extern struct zwave_mac lr_mac_a;

/** MAC of the end node. */
extern struct zwave_mac lr_mac_b;

/** Frames seen by radio C, in order; payload pointers are not kept. */
struct lr_c_log_state {
	/** When it arrived, in ms. */
	int64_t time_ms;
	/** The frame. */
	struct zwave_mac_frame f;
	/** Its signal strength. */
	int8_t rssi_dbm;
};
extern struct lr_c_log_state lr_c_log[MAX_LOG];

/** Entries in @ref c_log. */
extern size_t lr_c_log_len;

/** Frames delivered to B, and the last one. */
extern size_t lr_b_rx_len;

extern struct zwave_mac_frame lr_b_rx;

/** Frames delivered to A. */
extern size_t a_rx_len;

/** Radio C: record the frame. */
void lr_c_rx(const struct device *dev, const struct zwave_radio_rx_frame *rx, void *user);

/** MAC callback of B: record the frame. */
void lr_b_cb(struct zwave_mac *mac, const struct zwave_mac_frame *f, void *user_data);

/** MAC callback of A: count the frame. */
void a_cb(struct zwave_mac *mac, const struct zwave_mac_frame *f, void *user_data);

/** Put A on its plan and B and C on theirs, all started; logs empty. */
void use_regions(enum zwave_radio_region controller, enum zwave_radio_region node);

/** Before each test: the US plans, A on channel A. */
void lr_before(void);

/** Stop the MACs, whose work must not outlive a test. */
void lr_after(void);

/** Send a No Operation Command in Long Range and let the medium settle. */
int send(struct zwave_mac *mac, struct zwave_mac_tx tx);

/** Send one from A to a node, with an ACK asked for. */
int lr_send_a(uint16_t dst);

#endif /* ZWAVE_TESTS_BSIM_LR_COMMON_H_ */
