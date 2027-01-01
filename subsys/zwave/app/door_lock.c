/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Door Lock Device Type (5046 clause 7.3.5.1): Door Lock Command Class, version 4
 *	  (5046 clause 2.2.40), and Basic Command Class, version 2, mapped to it.
 *
 * The lock has a bolt and no handles, door or latch sensor, and only constant operation: it
 * stays as it was set. So its configuration has one value and every field of a Configuration Set
 * but the Operation Type is ignored.
 */

#include "app_internal.h"

/** Door Lock Operation Set. */
#define OPERATION_SET           0x01
/** Door Lock Operation Get. */
#define OPERATION_GET           0x02
/** Door Lock Operation Report. */
#define OPERATION_REPORT        0x03
/** Door Lock Configuration Set. */
#define CONFIGURATION_SET       0x04
/** Door Lock Configuration Get. */
#define CONFIGURATION_GET       0x05
/** Door Lock Configuration Report. */
#define CONFIGURATION_REPORT    0x06
/** Door Lock Capabilities Get. */
#define CAPABILITIES_GET        0x07
/** Door Lock Capabilities Report. */
#define CAPABILITIES_REPORT     0x08
/** Basic Set. */
#define BASIC_SET               0x01
/** Basic Get. */
#define BASIC_GET               0x02
/** Basic Report. */
#define BASIC_REPORT            0x03
/** Door Lock Mode: door unsecured; also the Basic value. */
#define MODE_UNSECURED          0x00
/** Door Lock Mode: door secured; also the Basic value. */
#define MODE_SECURED            0xFF
/** Door Condition: the bolt is unlocked. The door and latch bits are not supported: 0. */
#define CONDITION_BOLT_UNLOCKED BIT(1)
/** Lock timeout minutes and seconds in constant operation. */
#define NO_TIMEOUT              0xFE
/** Operation Type: constant. */
#define OPERATION_CONSTANT      0x01
/** Door Handles Modes: no handles. */
#define NO_HANDLES              0x00
/** Supported Operation Type bit mask: only constant operation. */
#define OPERATION_TYPES         BIT(OPERATION_CONSTANT)
/** Supported Door Components: the bolt. */
#define COMPONENT_BOLT          BIT(1)

/** Whether the lock was last set to secured. */
static bool target = true;
/** Whether the bolt sensor says it is not out. */
static bool bolt_in;

static bool secured(void)
{
	return target && !bolt_in;
}

static uint8_t mode(bool locked)
{
	return locked ? MODE_SECURED : MODE_UNSECURED;
}

/** Send the Operation Report as the response to @p ctx, or to the Lifeline. */
static void operation_report(const struct zwave_cc_ctx *ctx, bool lifeline)
{
	/* The duration is 0: nothing tells when a bolt that is not out will be. */
	const uint8_t buf[] = {ZWAVE_CC_DOOR_LOCK,
			       OPERATION_REPORT,
			       mode(secured()),
			       NO_HANDLES,
			       secured() ? 0 : CONDITION_BOLT_UNLOCKED,
			       NO_TIMEOUT,
			       NO_TIMEOUT,
			       mode(target),
			       0};

	if (lifeline) {
		zwave_cc_lifeline_report(ctx, buf, sizeof(buf));
	} else {
		zwave_cc_reply(ctx, buf, sizeof(buf));
	}
}

/** Operation Set and Basic Set: modes that are not advertised are ignored. */
static enum zwave_cc_status set(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
{
	const struct zwave_app_cb *cb = zwave_app_get_cb();

	if (len < 3 || (data[2] != MODE_UNSECURED && data[2] != MODE_SECURED)) {
		return ZWAVE_CC_FAIL;
	}
	target = data[2] == MODE_SECURED;
	if (cb->lock_set != NULL) {
		cb->lock_set(target);
	}
	operation_report(ctx, true);

	return ZWAVE_CC_SUCCESS;
}

static enum zwave_cc_status handle(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
{
	/* No auto-relock, hold and release, twist assist or block to block. */
	static const uint8_t configuration[] = {
		ZWAVE_CC_DOOR_LOCK,
		CONFIGURATION_REPORT,
		OPERATION_CONSTANT,
		NO_HANDLES,
		NO_TIMEOUT,
		NO_TIMEOUT,
		0,
		0,
		0,
		0,
		0,
	};
	/* One octet of Operation Types, two Door Lock Modes. */
	static const uint8_t capabilities[] = {
		ZWAVE_CC_DOOR_LOCK, CAPABILITIES_REPORT, 1,          OPERATION_TYPES, 2,
		MODE_UNSECURED,     MODE_SECURED,        NO_HANDLES, COMPONENT_BOLT,  0,
	};

	switch (data[1]) {
	case OPERATION_SET:
		return set(ctx, data, len);
	case OPERATION_GET:
		operation_report(ctx, false);
		return ZWAVE_CC_SUCCESS;
	case CONFIGURATION_SET:
		return len > 2 && data[2] == OPERATION_CONSTANT ? ZWAVE_CC_SUCCESS : ZWAVE_CC_FAIL;
	case CONFIGURATION_GET:
		zwave_cc_reply(ctx, configuration, sizeof(configuration));
		return ZWAVE_CC_SUCCESS;
	case CAPABILITIES_GET:
		zwave_cc_reply(ctx, capabilities, sizeof(capabilities));
		return ZWAVE_CC_SUCCESS;
	default:
		return ZWAVE_CC_NO_SUPPORT;
	}
}

static enum zwave_cc_status basic_handle(const struct zwave_cc_ctx *ctx, const uint8_t *data,
					 uint8_t len)
{
	const uint8_t report[] = {ZWAVE_CC_BASIC, BASIC_REPORT, mode(secured()), mode(target), 0};

	switch (data[1]) {
	case BASIC_SET:
		return set(ctx, data, len);
	case BASIC_GET:
		zwave_cc_reply(ctx, report, sizeof(report));
		return ZWAVE_CC_SUCCESS;
	default:
		return ZWAVE_CC_NO_SUPPORT;
	}
}

/** Report a local change from the application work queue, whose stack fits S2. */
static void local_report(struct k_work *work)
{
	ARG_UNUSED(work);

	operation_report(NULL, true);
}

static K_WORK_DEFINE(local_report_work, local_report);

void zwave_app_lock_update(bool locked)
{
	target = locked;
	k_work_submit_to_queue(&zwave_app_workq, &local_report_work);
}

void zwave_app_lock_bolt(bool out)
{
	bolt_in = !out;
	target = target || out;
	k_work_submit_to_queue(&zwave_app_workq, &local_report_work);
}

bool zwave_app_lock_get(void)
{
	return secured();
}

ZWAVE_CC_DEFINE(zwave_cc_door_lock, .cc = ZWAVE_CC_DOOR_LOCK, .version = 4, .in_nif = true,
		.lifeline_cmds = {OPERATION_REPORT, CONFIGURATION_REPORT}, .handle = handle);
/* Never advertised in the NIF (5046 clause 2.2.14.1.1). */
ZWAVE_CC_DEFINE(zwave_cc_basic, .cc = ZWAVE_CC_BASIC, .version = 2, .handle = basic_handle);
