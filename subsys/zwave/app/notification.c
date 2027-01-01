/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Notification Command Class, version 8 (5046 clause 2.2.76), of a push node with one
 *	  Notification Type: Access Control, for a door that opens and closes. Notification Sensor
 *	  Device Type (5046 clause 7.3.6.3).
 */

#include <string.h>

#include "app_internal.h"

/** Event Supported Get. */
#define EVENT_SUPPORTED_GET    0x01
/** Event Supported Report. */
#define EVENT_SUPPORTED_REPORT 0x02
/** Notification Get. */
#define NOTIFICATION_GET       0x04
/** Notification Report. */
#define NOTIFICATION_REPORT    0x05
/** Notification Set. */
#define NOTIFICATION_SET       0x06
/** Notification Supported Get. */
#define SUPPORTED_GET          0x07
/** Notification Supported Report. */
#define SUPPORTED_REPORT       0x08
/** Notification Type: Access Control. */
#define TYPE_ACCESS_CONTROL    0x06
/** Notification Type of a Get: any the node has. */
#define TYPE_ANY               0xFF
/** Event: none asked for in particular. */
#define EVENT_NONE             0x00
/** Event: window or door is open. */
#define EVENT_OPEN             0x16
/** Event: window or door is closed. */
#define EVENT_CLOSED           0x17
/** Event: not one of this node's. */
#define EVENT_UNKNOWN          0xFE
/** Notification Status: unsolicited reports are sent. */
#define STATUS_ON              0xFF
/** Notification Status: they are not. */
#define STATUS_OFF             0x00
/** Octets of the Event Supported bit mask. */
#define EVENT_MASK_LEN         (EVENT_CLOSED / 8 + 1)

/** Whether unsolicited reports are sent, stored. */
static uint8_t status = STATUS_ON;
/**
 * Whether the door is open.
 * shortcut: taken as closed at boot, call zwave_app_door_update() with the contact first.
 */
static bool open;

/** Encode a Notification Report of @p event. */
static void report(uint8_t event, const struct zwave_cc_ctx *ctx)
{
	/* No V1 alarm, no parameters and no sequence number. */
	const uint8_t buf[] = {ZWAVE_CC_NOTIFICATION,
			       NOTIFICATION_REPORT,
			       0,
			       0,
			       0,
			       status,
			       TYPE_ACCESS_CONTROL,
			       event,
			       0};

	if (ctx != NULL) {
		zwave_cc_reply(ctx, buf, sizeof(buf));
	} else if (status == STATUS_ON) {
		zwave_cc_lifeline_report(NULL, buf, sizeof(buf));
	}
}

static enum zwave_cc_status handle(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
{
	static const uint8_t supported[] = {ZWAVE_CC_NOTIFICATION, SUPPORTED_REPORT, 1,
					    BIT(TYPE_ACCESS_CONTROL)};
	uint8_t events[4 + EVENT_MASK_LEN] = {ZWAVE_CC_NOTIFICATION, EVENT_SUPPORTED_REPORT};
	uint8_t now = open ? EVENT_OPEN : EVENT_CLOSED;

	switch (data[1]) {
	case NOTIFICATION_GET:
		/* A shorter one is Alarm Get version 1, which this node need not answer. */
		if (len < 4 || (data[3] != TYPE_ANY && data[3] != TYPE_ACCESS_CONTROL)) {
			return ZWAVE_CC_FAIL;
		}
		if (data[3] != TYPE_ANY && len > 4 && data[4] != EVENT_NONE &&
		    data[4] != EVENT_OPEN && data[4] != EVENT_CLOSED) {
			now = EVENT_UNKNOWN;
		}
		report(now, ctx);
		return ZWAVE_CC_SUCCESS;
	case NOTIFICATION_SET:
		if (len < 4 || data[2] != TYPE_ACCESS_CONTROL ||
		    (data[3] != STATUS_ON && data[3] != STATUS_OFF)) {
			return ZWAVE_CC_FAIL;
		}
		status = data[3];
		zwave_store_notification();
		return ZWAVE_CC_SUCCESS;
	case SUPPORTED_GET:
		zwave_cc_reply(ctx, supported, sizeof(supported));
		return ZWAVE_CC_SUCCESS;
	case EVENT_SUPPORTED_GET:
		if (len < 3) {
			return ZWAVE_CC_FAIL;
		}
		events[2] = data[2];
		if (data[2] == TYPE_ACCESS_CONTROL) {
			events[3] = EVENT_MASK_LEN;
			events[4 + EVENT_OPEN / 8] |= BIT(EVENT_OPEN % 8);
			events[4 + EVENT_CLOSED / 8] |= BIT(EVENT_CLOSED % 8);
		}
		zwave_cc_reply(ctx, events, data[2] == TYPE_ACCESS_CONTROL ? sizeof(events) : 4);
		return ZWAVE_CC_SUCCESS;
	default:
		return ZWAVE_CC_NO_SUPPORT;
	}
}

/** Report a local change from the application work queue, whose stack fits S2. */
static void local_report(struct k_work *work)
{
	ARG_UNUSED(work);

	report(open ? EVENT_OPEN : EVENT_CLOSED, NULL);
}

static K_WORK_DEFINE(local_report_work, local_report);

void zwave_app_door_update(bool is_open)
{
	open = is_open;
	(void)k_work_submit_to_queue(&zwave_app_workq, &local_report_work);
}

bool zwave_app_door_get(void)
{
	return open;
}

uint8_t *zwave_notification_stored(void)
{
	return &status;
}

static void reset(void)
{
	status = STATUS_ON;
}

ZWAVE_CC_DEFINE(zwave_cc_notification, .cc = ZWAVE_CC_NOTIFICATION, .version = 8, .in_nif = true,
		.lifeline_cmds = {NOTIFICATION_REPORT}, .handle = handle, .reset = reset);
