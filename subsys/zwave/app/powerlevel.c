/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Powerlevel Command Class, version 1 (5046 clause 5.2.8).
 */

#include <zephyr/sys/byteorder.h>

#include "app_internal.h"

/** Powerlevel Set. */
#define POWERLEVEL_SET              0x01
/** Powerlevel Get. */
#define POWERLEVEL_GET              0x02
/** Powerlevel Report. */
#define POWERLEVEL_REPORT           0x03
/** Powerlevel Test Node Set. */
#define POWERLEVEL_TEST_NODE_SET    0x04
/** Powerlevel Test Node Get. */
#define POWERLEVEL_TEST_NODE_GET    0x05
/** Powerlevel Test Node Report. */
#define POWERLEVEL_TEST_NODE_REPORT 0x06
/** Power level: NormalPower (5046 Table 5.142). */
#define POWER_NORMAL                0x00
/** Power level: minus9dBm, the lowest. */
#define POWER_MINUS_9DBM            0x09
/** Test status: failed (5046 Table 5.148). */
#define TEST_FAILED                 0x00
/** Test status: success. */
#define TEST_SUCCESS                0x01
/** Test status: in progress. */
#define TEST_IN_PROGRESS            0x02
/** A test frame: the No Operation Command Class (5006 clause 4.3.1). */
#define NOP_CC                      0x00

/** Power level set by a controller. */
static uint8_t level;
/** When @ref level returns to NormalPower, in ms of uptime. */
static int64_t level_until;

/** The last test. */
static struct {
	/** Node that asked for it. */
	uint8_t requester;
	/** Security Class of the request, for the report. */
	uint8_t sec;
	/** Test NodeID, 0 if none. */
	uint8_t node;
	/** Power level of the test frames. */
	uint8_t level;
	/** Frames to send. */
	uint16_t count;
	/** Frames acknowledged. */
	uint16_t acked;
	/** Test status. */
	uint8_t status;
} test;

static void test_run(struct k_work *work);

/** Sends the test frames. */
static K_WORK_DEFINE(test_work, test_run);

/** Current power level, back to NormalPower once its timeout passed. */
static uint8_t current_level(void)
{
	if (level != POWER_NORMAL && k_uptime_get() >= level_until) {
		level = POWER_NORMAL;
	}

	return level;
}

/** Encode a Test Node Report. */
static void test_report(uint8_t report[6])
{
	report[0] = ZWAVE_CC_POWERLEVEL;
	report[1] = POWERLEVEL_TEST_NODE_REPORT;
	report[2] = test.node;
	report[3] = test.status;
	sys_put_be16(test.acked, &report[4]);
}

/** Send the test frames, then report the result to the requester. */
static void test_run(struct k_work *work)
{
	static const uint8_t nop[] = {NOP_CC};
	const struct zwave_cc_ctx ctx = {.src = test.requester, .sec = test.sec};
	uint8_t report[6];

	ARG_UNUSED(work);

	/*
	 * shortcut: frames go at normal power, direct first then over return routes; reduce the
	 * power and send direct only once the MAC has per-frame power steps.
	 */
	for (uint16_t i = 0; i < test.count; i++) {
		test.acked += zwave_nwk_send(zwave_app_nwk(), test.node, nop, sizeof(nop)) == 0;
	}
	test.status = test.acked > 0 ? TEST_SUCCESS : TEST_FAILED;
	test_report(report);
	zwave_cc_reply(&ctx, report, sizeof(report));
}

static enum zwave_cc_status handle(const struct zwave_cc_ctx *ctx, const uint8_t *data,
				   uint8_t len)
{
	switch (data[1]) {
	case POWERLEVEL_SET:
		if (len < 4 || data[2] > POWER_MINUS_9DBM ||
		    (data[2] != POWER_NORMAL && data[3] == 0)) {
			return ZWAVE_CC_FAIL;
		}
		/* shortcut: the radio keeps its power; allowed by 5046 clause 5.2.8.1. */
		level = data[2];
		level_until = k_uptime_get() + data[3] * MSEC_PER_SEC;
		return ZWAVE_CC_SUCCESS;
	case POWERLEVEL_GET: {
		uint8_t lvl = current_level();
		int64_t left = lvl == POWER_NORMAL ? 0 : level_until - k_uptime_get();
		const uint8_t report[] = {ZWAVE_CC_POWERLEVEL, POWERLEVEL_REPORT, lvl,
					  DIV_ROUND_UP(left, MSEC_PER_SEC)};

		zwave_cc_reply(ctx, report, sizeof(report));
		return ZWAVE_CC_SUCCESS;
	}
	case POWERLEVEL_TEST_NODE_SET:
		if (len < 6 || data[3] > POWER_MINUS_9DBM || sys_get_be16(&data[4]) == 0 ||
		    test.status == TEST_IN_PROGRESS || ctx->group) {
			return ZWAVE_CC_FAIL;
		}
		test.requester = ctx->src;
		test.sec = ctx->sec;
		test.node = data[2];
		test.level = data[3];
		test.count = sys_get_be16(&data[4]);
		test.acked = 0;
		test.status = TEST_IN_PROGRESS;
		k_work_submit_to_queue(&zwave_app_workq, &test_work);
		return ZWAVE_CC_SUCCESS;
	case POWERLEVEL_TEST_NODE_GET: {
		uint8_t report[6];

		test_report(report);
		zwave_cc_reply(ctx, report, sizeof(report));
		return ZWAVE_CC_SUCCESS;
	}
	default:
		return ZWAVE_CC_NO_SUPPORT;
	}
}

static void reset(void)
{
	level = POWER_NORMAL;
	if (test.status != TEST_IN_PROGRESS) {
		test.node = 0;
		test.status = TEST_FAILED;
		test.acked = 0;
	}
}

ZWAVE_CC_DEFINE(zwave_cc_powerlevel, .cc = ZWAVE_CC_POWERLEVEL, .version = 1, .in_nif = true,
		.handle = handle, .reset = reset);
