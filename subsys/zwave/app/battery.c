/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Battery Command Class, version 3 (5046 clauses 3.2.11 to 3.2.13), for a primary,
 *	  not rechargeable battery.
 */

#include <zephyr/sys/util.h>

#include "app_internal.h"

/** Battery Get. */
#define BATTERY_GET           0x02
/** Battery Report. */
#define BATTERY_REPORT        0x03
/** Battery Health Get. */
#define BATTERY_HEALTH_GET    0x04
/** Battery Health Report. */
#define BATTERY_HEALTH_REPORT 0x05
/** Level: a full battery, in percent. */
#define LEVEL_MAX             100
/** Level: low battery warning, only sent unsolicited. */
#define LEVEL_WARNING         0xFF
/** Report flags: replace the battery soon; the rest describes rechargeable batteries. */
#define FLAG_REPLACE_SOON     BIT(0)
/** Health Report: maximum capacity unknown. */
#define CAPACITY_UNKNOWN      0xFF
/** Health Report: no temperature follows. */
#define TEMPERATURE_UNKNOWN   0x00
/** How far above the low level the battery was replaced, not just read higher, in percent. */
#define HYSTERESIS            10
/** Length of a Battery Report. */
#define REPORT_LEN            5

/** Level in percent. */
static uint8_t level = LEVEL_MAX;
/** The Lifeline was warned of this battery. */
static bool warned;

/** Encode a Battery Report with @p value as its level. */
static void report(uint8_t value, uint8_t buf[REPORT_LEN])
{
	buf[0] = ZWAVE_CC_BATTERY;
	buf[1] = BATTERY_REPORT;
	buf[2] = value;
	buf[3] = level <= CONFIG_ZWAVE_APP_BATTERY_LOW ? FLAG_REPLACE_SOON : 0;
	buf[4] = 0;
}

static enum zwave_cc_status handle(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
{
	static const uint8_t health[] = {ZWAVE_CC_BATTERY, BATTERY_HEALTH_REPORT, CAPACITY_UNKNOWN,
					 TEMPERATURE_UNKNOWN};
	uint8_t buf[REPORT_LEN];

	ARG_UNUSED(len);

	switch (data[1]) {
	case BATTERY_GET:
		report(level, buf);
		zwave_cc_reply(ctx, buf, sizeof(buf));
		return ZWAVE_CC_SUCCESS;
	case BATTERY_HEALTH_GET:
		zwave_cc_reply(ctx, health, sizeof(health));
		return ZWAVE_CC_SUCCESS;
	default:
		return ZWAVE_CC_NO_SUPPORT;
	}
}

/**
 * @brief Report a measurement to the Lifeline, from the application work queue.
 *
 * The first low one of a battery is the warning, the others give the level (5032 registry).
 */
static void report_fn(struct k_work *work)
{
	uint8_t buf[REPORT_LEN];
	bool low = level <= CONFIG_ZWAVE_APP_BATTERY_LOW;
	size_t n;

	ARG_UNUSED(work);

	(void)zwave_assoc_lifeline(&n);
	if (level > CONFIG_ZWAVE_APP_BATTERY_LOW + HYSTERESIS) {
		warned = false;
	}
	if (n == 0) {
		return;
	}
	report(low && !warned ? LEVEL_WARNING : level, buf);
	warned |= low;
	zwave_cc_lifeline_report(NULL, buf, sizeof(buf));
}

static K_WORK_DEFINE(report_work, report_fn);

void zwave_app_battery_update(uint8_t percent)
{
	level = MIN(percent, LEVEL_MAX);
	k_work_submit_to_queue(&zwave_app_workq, &report_work);
}

/** A new network was not warned yet. */
static void reset(void)
{
	warned = false;
}

ZWAVE_CC_DEFINE(zwave_cc_battery, .cc = ZWAVE_CC_BATTERY, .version = 3, .in_nif = true,
		.lifeline_cmds = {BATTERY_REPORT}, .handle = handle, .reset = reset);
