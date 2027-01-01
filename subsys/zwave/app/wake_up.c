/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Wake Up Command Class, version 3 (5046 clauses 3.2.48 to 3.2.50), of a node that sleeps
 *	  with its radio off, without Wake Up on Demand.
 *
 * A Wake Up period starts with a Wake Up Notification, or with the inclusion, for the controller
 * to interview the node. It ends with No More Information, or 10 s after the last command came
 * (5046 clause 8.2.8.2).
 */

#include <zephyr/sys/byteorder.h>

#include "app_internal.h"

/** Wake Up Interval Set. */
#define INTERVAL_SET        0x04
/** Wake Up Interval Get. */
#define INTERVAL_GET        0x05
/** Wake Up Interval Report. */
#define INTERVAL_REPORT     0x06
/** Wake Up Notification. */
#define NOTIFICATION        0x07
/** Wake Up No More Information. */
#define NO_MORE_INFORMATION 0x08
/** Wake Up Interval Capabilities Get. */
#define CAPABILITIES_GET    0x09
/** Wake Up Interval Capabilities Report. */
#define CAPABILITIES_REPORT 0x0A
/** Length of a Wake Up Interval Set: interval and NodeID. */
#define SET_LEN             6
/** Shortest interval, in s. */
#define INTERVAL_MIN_S      60
/** Longest interval, in s. */
#define INTERVAL_MAX_S      86400
/** Interval until a controller sets one, in s. */
#define INTERVAL_DEFAULT_S  3600
/** Intervals are multiples of this, in s. */
#define INTERVAL_STEP_S     60
/** How long the node stays awake after the last command of a Wake Up period, in ms. */
#define AWAKE_MS            10000
/**
 * Time from a wake-up by hand to the notification, in ms: a controller that answers the NIF of
 * learn mode, sent with the same press, is done by then.
 */
#define BY_HAND_MS          1000
/** Time until another try while a Lifeline report is not confirmed, in ms. */
#define BUSY_MS             100

/** What a controller sets, stored. */
static struct zwave_wake_up_stored config = {.interval_s = INTERVAL_DEFAULT_S};
/** Whether a Wake Up period runs. */
static bool awake;

static void interval_fn(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(interval_work, interval_fn);
static void notify_fn(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(notify_work, notify_fn);
static void end_fn(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(end_work, end_fn);

/** Count the interval from now; 0 for no timer. */
static void schedule(void)
{
	if (config.interval_s == 0) {
		(void)k_work_cancel_delayable(&interval_work);
	} else {
		(void)k_work_reschedule_for_queue(&zwave_app_workq, &interval_work,
						  K_SECONDS(config.interval_s));
	}
}

/** Keep the radio on for another 10 s of a Wake Up period. */
static void stay(void)
{
	zwave_mac_stay_awake(&zwave_app_nwk()->mac, AWAKE_MS);
	(void)k_work_reschedule_for_queue(&zwave_app_workq, &end_work, K_MSEC(AWAKE_MS));
}

static void end_fn(struct k_work *work)
{
	ARG_UNUSED(work);

	awake = false;
}

/** Tell the Wake Up destination, else the SUC, that the node is awake. */
static void notify_fn(struct k_work *work)
{
	static const uint8_t buf[] = {ZWAVE_CC_WAKE_UP, NOTIFICATION};
	struct zwave_nwk *nwk = zwave_app_nwk();
	const uint8_t dst = config.node != 0 ? config.node : zwave_nwk_suc_id(nwk);

	/* shortcut: without a destination nothing is told; broadcast it if a controller without
	 * S2 and SUC route ever needs to learn of the node so.
	 */
	if (zwave_nwk_node_id(nwk) == ZWAVE_NODE_ID_UNINIT || dst == 0) {
		return;
	}
	/* Two S2 exchanges at once would cross and lose the nonce synchronisation. */
	if (zwave_cc_lifeline_pending()) {
		(void)k_work_reschedule_for_queue(
			&zwave_app_workq, k_work_delayable_from_work(work), K_MSEC(BUSY_MS));
		return;
	}
	awake = true;
	stay();
	(void)zwave_cc_send(dst, zwave_highest_sec(), buf, sizeof(buf));
	stay();
}

static void interval_fn(struct k_work *work)
{
	ARG_UNUSED(work);

	schedule();
	(void)k_work_reschedule_for_queue(&zwave_app_workq, &notify_work, K_NO_WAIT);
}

void zwave_app_wake_up(void)
{
	(void)k_work_reschedule_for_queue(&zwave_app_workq, &notify_work, K_MSEC(BY_HAND_MS));
}

void zwave_wake_up_included(void)
{
	schedule();
	awake = true;
	stay();
}

void zwave_wake_up_heard(void)
{
	if (awake) {
		stay();
	}
}

struct zwave_wake_up_stored *zwave_wake_up_stored(void)
{
	return &config;
}

void zwave_wake_up_start(void)
{
	schedule();
}

/** Set, with the interval brought to a supported one (5046 clause 3.2.49.2). */
static void set(const uint8_t *data)
{
	uint32_t s = sys_get_be24(&data[2]);

	if (s != 0) {
		s = CLAMP(s - s % INTERVAL_STEP_S, INTERVAL_MIN_S, INTERVAL_MAX_S);
	}
	config.interval_s = s;
	config.node = data[5];
	schedule();
	zwave_store_wake_up();
}

static enum zwave_cc_status handle(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
{
	uint8_t interval[] = {ZWAVE_CC_WAKE_UP, INTERVAL_REPORT, 0, 0, 0, config.node};
	uint8_t caps[] = {ZWAVE_CC_WAKE_UP, CAPABILITIES_REPORT, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
			  /* No Wake Up on Demand. */
			  0};

	switch (data[1]) {
	case INTERVAL_SET:
		if (len < SET_LEN || ctx->group) {
			return ZWAVE_CC_FAIL;
		}
		set(data);
		return ZWAVE_CC_SUCCESS;
	case INTERVAL_GET:
		sys_put_be24(config.interval_s, &interval[2]);
		zwave_cc_reply(ctx, interval, sizeof(interval));
		return ZWAVE_CC_SUCCESS;
	case CAPABILITIES_GET:
		sys_put_be24(INTERVAL_MIN_S, &caps[2]);
		sys_put_be24(INTERVAL_MAX_S, &caps[5]);
		sys_put_be24(INTERVAL_DEFAULT_S, &caps[8]);
		sys_put_be24(INTERVAL_STEP_S, &caps[11]);
		zwave_cc_reply(ctx, caps, sizeof(caps));
		return ZWAVE_CC_SUCCESS;
	case NO_MORE_INFORMATION:
		if (!ctx->group) {
			awake = false;
			(void)k_work_cancel_delayable(&end_work);
			/* The MAC sent its ACK already. */
			zwave_mac_stay_awake(&zwave_app_nwk()->mac, 0);
		}
		return ZWAVE_CC_SUCCESS;
	default:
		return ZWAVE_CC_NO_SUPPORT;
	}
}

/** Also called before the network layer is set up: touch nothing of it. */
static void reset(void)
{
	config = (struct zwave_wake_up_stored){.interval_s = INTERVAL_DEFAULT_S};
	awake = false;
	(void)k_work_cancel_delayable(&end_work);
	(void)k_work_cancel_delayable(&interval_work);
	(void)k_work_cancel_delayable(&notify_work);
}

/* Never in the Lifeline (5046 clause 3.2.48.2). */
ZWAVE_CC_DEFINE(zwave_cc_wake_up, .cc = ZWAVE_CC_WAKE_UP, .version = 3, .in_nif = true,
		.handle = handle, .reset = reset);
