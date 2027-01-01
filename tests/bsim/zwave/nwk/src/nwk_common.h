/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief What the tests of nwk*.c share.
 */

#ifndef ZWAVE_TESTS_BSIM_NWK_COMMON_H_
#define ZWAVE_TESTS_BSIM_NWK_COMMON_H_

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include "zwave_test.h"
#include <zephyr/zwave/nwk.h>
#include "nwk_internal.h"
#include "zwave_radio_remote.h"

/** HomeID of the controller's network. */
#define HOME_ID 0xC0FFEE01

/** NodeID of the controller. */
#define CTL 1

/** NodeID given to end node B. */
#define NODE_B 2

/** NodeID given to end node C. */
#define NODE_C 3

/** A NodeID no node has. */
#define NODE_NONE 9

/** Transfer Presentation Option: NWI and include (5006 Table 4.39). */
#define TP_INCLUDE 0x05

/** EU channel F2, the R1/R2 channel (5005 Table 3.1). */
#define EU_CH_R1_R2 1

/** EU channel F1, the R3 channel. */
#define EU_CH_R3 0

/** How long the network may take to settle after a step. */
#define SETTLE K_MSEC(300)

/** Most frames the controller records. */
#define MAX_LOG 16

/** Session Tx Random Interval of a new Explore Frame, in ms (5006 Table 4.20). */
#define EXPLORE_INTERVAL 250

/** The longest four repeaters back off for together, with slack (5006 clause 4.2.3.1.6). */
#define EXPLORE_SETTLE K_MSEC(2700)

/** Generic Device Class of the test nodes: Binary Switch. */
#define GENERIC_SWITCH 0x10

/** Specific Device Class: Power Switch. */
#define SPECIFIC_POWER 0x01

static const struct device *const radio_a = DEVICE_DT_GET(DT_NODELABEL(radio_a));

static const struct device *const radio_b = DEVICE_DT_GET(DT_NODELABEL(radio_b));

static const struct device *const radio_c = DEVICE_DT_GET(DT_NODELABEL(radio_c));

/** Command Classes the end nodes advertise. */
static const uint8_t ccs[] = {0x5e, 0x25, 0x86};

/** What the end nodes advertise. */
static const struct zwave_nwk_node_info info = {
	.generic = GENERIC_SWITCH,
	.specific = SPECIFIC_POWER,
	.cmd_classes = ccs,
	.cmd_classes_len = sizeof(ccs),
};

/** The controller's MAC. */
extern struct zwave_mac ctl;

/** End node B. */
extern struct zwave_nwk nwk_b;

/** End node C. */
extern struct zwave_nwk nwk_c;

/** A frame the controller received, with a copy of its payload. */
struct logged {
	/** The MPDU; @c payload points to @ref data. */
	struct zwave_mac_frame f;
	/** Copy of the payload. */
	uint8_t data[ZWAVE_RADIO_MAX_FRAME_SIZE];
};

/** Channel the controller sends on. */
extern uint8_t ctl_channel;

/** Data rate the controller sends at. */
extern enum zwave_radio_rate ctl_rate;

/** Frames the controller received. */
extern struct logged ctl_log[MAX_LOG];

/** Entries in @ref ctl_log. */
extern size_t ctl_log_len;

/** Last network event of each end node, or -1. */
extern int last_event_b, last_event_c;

/** Last application frame each end node received. */
extern struct logged app_b, app_c;

/** Application frames received by each end node. */
extern int app_b_count, app_c_count;

/** Controller MAC callback: record everything. */
void ctl_rx(struct zwave_mac *mac, const struct zwave_mac_frame *f, void *user_data);

/** End node application frame callback. */
void app_rx(struct zwave_nwk *nwk, const struct zwave_nwk_rx *rx);

/** End node event callback. */
void event(struct zwave_nwk *nwk, enum zwave_nwk_event evt);

static const struct zwave_nwk_cb cb = {.rx = app_rx, .event = event};

/**
 * @brief Send from the controller, by default at R2.
 *
 * @param dst Destination NodeID.
 * @param data Payload.
 * @param len Its length.
 * @param ack Whether to ask for a MAC ACK.
 * @return The result of @ref zwave_mac_send.
 */
int ctl_send(uint8_t dst, const uint8_t *data, uint8_t len, bool ack);

/**
 * @brief Send a routed frame from the controller.
 *
 * @param dst Destination NodeID.
 * @param h Routing header.
 * @param data DLPDU after it.
 * @param len Its length.
 */
void ctl_send_routed(uint8_t dst, const struct zwave_nwk_rhdr *h, const uint8_t *data, uint8_t len);

/**
 * @brief Find the first frame the controller got with a Z-Wave Protocol command.
 *
 * @param cmd The command.
 * @return The frame, or NULL.
 */
const struct logged *ctl_find(uint8_t cmd);

/** Count the frames the controller got with a Z-Wave Protocol command. */
int ctl_count(uint8_t cmd);

/**
 * @brief Send an Explore Frame from the controller.
 *
 * @param dst Destination NodeID.
 * @param seq MAC sequence number.
 * @param h Explore header.
 * @param body What follows it.
 * @param len Its length.
 */
void ctl_send_explore(uint8_t dst, uint8_t seq, const struct zwave_nwk_ehdr *h, const uint8_t *body,
		      uint8_t len);

/**
 * @brief Find an Explore Frame the controller got.
 *
 * @param cmd Its Command.
 * @param[out] h Its header.
 * @param[out] count How many the controller got; may be NULL.
 * @return The first, or NULL.
 */
const struct logged *ctl_find_explore(enum zwave_nwk_explore_cmd cmd, struct zwave_nwk_ehdr *h,
				      int *count);

/** Find the last routed frame from @p src the controller got, or NULL. */
const struct logged *ctl_find_routed(uint8_t src);

/** Fresh controller and end nodes: B new to any network, C included as NodeID 3. */
void start_nodes(enum zwave_radio_region region);

/** The nodes start in the EU. */
void before(void);

/** Stop the end nodes, whose work must not outlive a test. */
void after(void);

/** Include node B as NodeID 2 with the classic procedure of 5006 Figures 4.21 and 4.45. */
void include_b(void);

/** Payload node C sends over its return route. */
static const uint8_t route_report[] = {0x25, 0x03, 0x00};

/** Result of zwave_nwk_send() in @ref send_thread. */
extern int send_result;

/** Send @ref route_report from node C to the controller. */
void send_thread_fn(void *p1, void *p2, void *p3);

/** Stack of @ref send_thread. */
K_THREAD_STACK_DECLARE(send_stack, 2048);

/** Thread that sends while the test plays the controller. */
extern struct k_thread send_thread;

/** Start @ref send_thread. */
void send_start(void);

/** A new Normal Explore Frame's header. */
static const struct zwave_nwk_ehdr normal = {
	.cmd = ZWAVE_NWK_EXPLORE_NORMAL,
	.interval_ms = EXPLORE_INTERVAL,
	.ttl = ZWAVE_NWK_EXPLORE_TTL,
};

#endif /* ZWAVE_TESTS_BSIM_NWK_COMMON_H_ */
