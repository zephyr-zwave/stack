/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Binary Switch Device Type (5046 clause 7.3.5.9): Binary Switch Command Class,
 *	  version 2 (5046 clause 2.2.21), and Basic Command Class, version 2 (5046 clause
 *	  2.2.15), mapped to it (5046 Table 7.20).
 */

#include "app_internal.h"

/** Set; same value in Basic and Binary Switch. */
#define SWITCH_SET    0x01
/** Get. */
#define SWITCH_GET    0x02
/** Report. */
#define SWITCH_REPORT 0x03
/** Value: off (5046 Table 2.103). */
#define VALUE_OFF     0x00
/** Highest value of the 1..99 "on" range. */
#define VALUE_ON_MAX  0x63
/** Value: on. */
#define VALUE_ON      0xFF

/** Switch state. */
static bool state;

/**
 * @brief Encode a version 2 Report: Current Value, Target Value, Duration.
 *
 * Changes are instant, so the target is the current value and the duration 0.
 *
 * @param cc Basic or Binary Switch.
 * @param buf Output, 5 bytes.
 */
static void report(uint8_t cc, uint8_t buf[5])
{
	buf[0] = cc;
	buf[1] = SWITCH_REPORT;
	buf[2] = state ? VALUE_ON : VALUE_OFF;
	buf[3] = buf[2];
	buf[4] = 0;
}

/** Apply a state and report it to the Lifeline as a Binary Switch Report. */
static void apply(const struct zwave_cc_ctx *ctx, bool on)
{
	const struct zwave_app_cb *cb = zwave_app_get_cb();
	uint8_t buf[5];

	state = on;
	if (ctx != NULL && cb->switch_set != NULL) {
		cb->switch_set(on);
	}
	report(ZWAVE_CC_SWITCH_BINARY, buf);
	zwave_cc_lifeline_report(ctx, buf, sizeof(buf));
}

static enum zwave_cc_status handle(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
{
	uint8_t buf[5];

	switch (data[1]) {
	case SWITCH_SET:
		/* The Duration of a version 2 Set is ignored: changes are instant. */
		if (len < 3 || (data[2] > VALUE_ON_MAX && data[2] != VALUE_ON)) {
			return ZWAVE_CC_FAIL;
		}
		apply(ctx, data[2] != VALUE_OFF);
		return ZWAVE_CC_SUCCESS;
	case SWITCH_GET:
		report(data[0], buf);
		zwave_cc_reply(ctx, buf, sizeof(buf));
		return ZWAVE_CC_SUCCESS;
	default:
		return ZWAVE_CC_NO_SUPPORT;
	}
}

/** Report a local change from the application work queue, whose stack fits S2. */
static void local_report(struct k_work *work)
{
	uint8_t buf[5];

	ARG_UNUSED(work);

	report(ZWAVE_CC_SWITCH_BINARY, buf);
	zwave_cc_lifeline_report(NULL, buf, sizeof(buf));
}

static K_WORK_DEFINE(local_report_work, local_report);

void zwave_app_switch_update(bool on)
{
	state = on;
	k_work_submit_to_queue(&zwave_app_workq, &local_report_work);
}

bool zwave_app_switch_get(void)
{
	return state;
}

ZWAVE_CC_DEFINE(zwave_cc_switch_binary, .cc = ZWAVE_CC_SWITCH_BINARY, .version = 2, .in_nif = true,
		.lifeline_cmds = {SWITCH_REPORT}, .handle = handle);
/* Never advertised in the NIF (5046 clause 2.2.14.1.1). */
ZWAVE_CC_DEFINE(zwave_cc_basic, .cc = ZWAVE_CC_BASIC, .version = 2, .handle = handle);
