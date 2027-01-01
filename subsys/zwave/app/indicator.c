/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Indicator Command Class, version 3 (5046 clauses 3.2.26 and 3.2.27): the Identify
 *	  indicator a Z-Wave Plus v2 node supports (5046 clause 7.2.3).
 */

#include "app_internal.h"

/** Indicator Set. */
#define INDICATOR_SET              0x01
/** Indicator Get. */
#define INDICATOR_GET              0x02
/** Indicator Report. */
#define INDICATOR_REPORT           0x03
/** Indicator Supported Get. */
#define INDICATOR_SUPPORTED_GET    0x04
/** Indicator Supported Report. */
#define INDICATOR_SUPPORTED_REPORT 0x05
/** Indicator Set/Report: Indicator Object Count. */
#define OBJECT_COUNT               GENMASK(4, 0)
/** Octets before the indicator objects. */
#define OBJECTS_OFFSET             4
/** Octets per indicator object: Indicator ID, Property ID, Value. */
#define OBJECT_LEN                 3
/** Indicator ID: Node Identify (5042 registry). */
#define INDICATOR_IDENTIFY         0x50
/** Property ID: On/Off Periods, in 1/10 s (5042 registry). */
#define PROP_PERIOD                0x03
/** Property ID: On/Off Cycles. */
#define PROP_CYCLES                0x04
/** Property ID: On time within an On/Off period, in 1/10 s; 0 means symmetric. */
#define PROP_ON_TIME               0x05
/** On/Off Cycles: run until stopped. */
#define CYCLES_FOREVER             0xFF
/** Highest Indicator 0 value but for 0xFF (5046 clause 3.2.25.2). */
#define INDICATOR_0_MAX            0x63
/** Indicator 0 fully on. */
#define INDICATOR_0_ON             0xFF
/** Period used when a controller sets Indicator 0, mapped to On/Off Cycles; 1/10 s. */
#define INDICATOR_0_PERIOD         10
/** Milliseconds per period unit. */
#define MS_PER_DECISECOND          100

/** Identify state: the last values set, cycles counting down. */
static struct {
	uint8_t period;
	uint8_t cycles;
	uint8_t on_time;
	/** Whether the indicator is on now. */
	bool on;
} id;

static void identify_step(struct k_work *work);
static void report_end(struct k_work *work);

/** Toggles the indicator. */
static K_WORK_DELAYABLE_DEFINE(identify_work, identify_step);
/** Reports that the last cycle ended, on the queue that may send. */
static K_WORK_DEFINE(end_work, report_end);

/** Switch the indicator and remember it. */
static void set_led(bool on)
{
	const struct zwave_app_cb *cb = zwave_app_get_cb();

	id.on = on;
	if (cb->identify != NULL) {
		cb->identify(on);
	}
}

/** Milliseconds the indicator stays on in each period. */
static uint32_t on_ms(void)
{
	if (id.on_time != 0 && id.on_time <= id.period) {
		return id.on_time * MS_PER_DECISECOND;
	}

	return id.period * MS_PER_DECISECOND / 2;
}

/** End of an on or off phase. */
static void identify_step(struct k_work *work)
{
	ARG_UNUSED(work);

	if (id.on) {
		set_led(false);
		k_work_reschedule(&identify_work, K_MSEC(id.period * MS_PER_DECISECOND - on_ms()));
		return;
	}
	if (id.cycles != CYCLES_FOREVER && id.cycles > 0) {
		id.cycles--;
	}
	if (id.cycles == 0) {
		id.period = 0;
		id.on_time = 0;
		k_work_submit_to_queue(&zwave_app_workq, &end_work);
		return;
	}
	set_led(true);
	k_work_reschedule(&identify_work, K_MSEC(on_ms()));
}

/** Start toggling, or stop if @p period or @p cycles is 0. */
static void identify_start(uint8_t period, uint8_t cycles, uint8_t on_time)
{
	k_work_cancel_delayable(&identify_work);
	if (period == 0 || cycles == 0) {
		id.period = id.cycles = id.on_time = 0;
		set_led(false);
		return;
	}
	id.period = period;
	id.cycles = cycles;
	id.on_time = on_time;
	set_led(true);
	k_work_reschedule(&identify_work, K_MSEC(on_ms()));
}

/**
 * @brief Encode an Indicator Report.
 *
 * @param ind Indicator ID asked for.
 * @param buf Output, at least 13 bytes.
 * @return Its length.
 */
static uint8_t report(uint8_t ind, uint8_t *buf)
{
	uint8_t n = 0;

	buf[n++] = ZWAVE_CC_INDICATOR;
	buf[n++] = INDICATOR_REPORT;
	buf[n++] = id.cycles; /* Indicator 0 maps to Identify's On/Off Cycles. */
	if (ind != INDICATOR_IDENTIFY) {
		/* Unsupported: one object with Property ID and Value 0. */
		buf[n++] = 1;
		buf[n++] = ind;
		buf[n++] = 0;
		buf[n++] = 0;
		return n;
	}
	buf[n++] = 3;
	buf[n++] = INDICATOR_IDENTIFY;
	buf[n++] = PROP_PERIOD;
	buf[n++] = id.period;
	buf[n++] = INDICATOR_IDENTIFY;
	buf[n++] = PROP_CYCLES;
	buf[n++] = id.cycles;
	buf[n++] = INDICATOR_IDENTIFY;
	buf[n++] = PROP_ON_TIME;
	buf[n++] = id.on_time;

	return n;
}

/** Identify ended by itself: the Lifeline hears of it (5046 clause 7.2.6.3.2). */
static void report_end(struct k_work *work)
{
	uint8_t buf[16];

	ARG_UNUSED(work);
	zwave_cc_lifeline_report(NULL, buf, report(INDICATOR_IDENTIFY, buf));
}

/**
 * Indicator Set: Indicator 0, or Identify objects; unspecified properties are 0. FAIL if any part
 * was ignored (5046 clause 4.2.8.5.1).
 */
static enum zwave_cc_status set(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
{
	uint8_t count = len > 3 ? FIELD_GET(OBJECT_COUNT, data[3]) : 0;
	uint8_t period = 0, cycles = 0, on_time = 0;
	bool identify = false, ignored = false;
	uint8_t buf[16];

	if (len < 3) {
		return ZWAVE_CC_FAIL;
	}
	if (count == 0) {
		if (data[2] > INDICATOR_0_MAX && data[2] != INDICATOR_0_ON) {
			return ZWAVE_CC_FAIL;
		}
		identify_start(data[2] ? INDICATOR_0_PERIOD : 0, data[2], 0);
	} else {
		for (uint8_t i = 0; i < count; i++) {
			const uint8_t *o = &data[OBJECTS_OFFSET + i * OBJECT_LEN];

			if (OBJECTS_OFFSET + (i + 1) * OBJECT_LEN > len) {
				return ZWAVE_CC_FAIL;
			}
			if (o[0] != INDICATOR_IDENTIFY) {
				ignored = true;
				continue;
			}
			switch (o[1]) {
			case PROP_PERIOD:
				period = o[2];
				break;
			case PROP_CYCLES:
				cycles = o[2];
				break;
			case PROP_ON_TIME:
				on_time = o[2];
				break;
			default:
				ignored = true;
				continue;
			}
			identify = true;
		}
		if (!identify) {
			return ZWAVE_CC_FAIL;
		}
		identify_start(period, cycles, on_time);
	}
	zwave_cc_lifeline_report(ctx, buf, report(INDICATOR_IDENTIFY, buf));

	return ignored ? ZWAVE_CC_FAIL : ZWAVE_CC_SUCCESS;
}

static enum zwave_cc_status handle(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
{
	uint8_t buf[16];

	switch (data[1]) {
	case INDICATOR_SET:
		return set(ctx, data, len);
	case INDICATOR_GET:
		/* A version 1 Get has no Indicator ID: Indicator 0 is Identify. */
		zwave_cc_reply(ctx, buf, report(len > 2 ? data[2] : INDICATOR_IDENTIFY, buf));
		return ZWAVE_CC_SUCCESS;
	case INDICATOR_SUPPORTED_GET: {
		bool ours = len > 2 && (data[2] == 0 || data[2] == INDICATOR_IDENTIFY);
		const uint8_t rsp[] = {ZWAVE_CC_INDICATOR,
				       INDICATOR_SUPPORTED_REPORT,
				       ours ? INDICATOR_IDENTIFY : 0,
				       0, /* Next Indicator ID: none */
				       ours ? 1 : 0,
				       BIT(PROP_PERIOD) | BIT(PROP_CYCLES) | BIT(PROP_ON_TIME)};

		zwave_cc_reply(ctx, rsp, ours ? sizeof(rsp) : sizeof(rsp) - 1);
		return ZWAVE_CC_SUCCESS;
	}
	default:
		return ZWAVE_CC_NO_SUPPORT;
	}
}

static void reset(void)
{
	identify_start(0, 0, 0);
}

ZWAVE_CC_DEFINE(zwave_cc_indicator, .cc = ZWAVE_CC_INDICATOR, .version = 3, .in_nif = true,
		.lifeline_cmds = {INDICATOR_REPORT}, .handle = handle, .reset = reset);
