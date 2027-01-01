/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Powerlevel Command Class, version 1 (5046 clause 5.2.8).
 */

#include <string.h>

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
/**
 * Pause after a test frame, in ms: aMacMaxRetransmitDelay (G.9959 Table 8-19), so that a node that
 * waits for a clear channel finds it. Without it the only gap is the one before the ACK, and what
 * that node sends there collides with the ACK.
 */
#define TEST_PAUSE_MS               40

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
	/** Frames left to send; 0 if no test runs. */
	uint16_t count;
	/** Frames acknowledged. */
	uint16_t acked;
	/** Test status. */
	uint8_t status;
} test;
/** Protects @ref test; never held while sending. */
static K_MUTEX_DEFINE(test_lock);

static void test_run(struct k_work *work);

/** Sends the test frames. */
static K_WORK_DELAYABLE_DEFINE(test_work, test_run);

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

/**
 * Send one test frame and schedule the next, so that a long test keeps nothing else waiting, here
 * or on air; after the last, report the result to the requester.
 */
static void test_run(struct k_work *work)
{
	struct zwave_cc_ctx ctx;
	uint8_t report[6];
	uint8_t node, damping;
	bool acked;

	ARG_UNUSED(work);

	k_mutex_lock(&test_lock, K_FOREVER);
	node = test.node;
	/* The power level is the reduction in dB. */
	damping = test.level;
	k_mutex_unlock(&test_lock);
	if (node == 0) {
		return;
	}
	acked = zwave_nwk_send_test(zwave_app_nwk(), node, damping, false) == 0;

	k_mutex_lock(&test_lock, K_FOREVER);
	if (test.count == 0) {
		/* Reset meanwhile. */
		k_mutex_unlock(&test_lock);
		return;
	}
	test.acked += acked;
	if (--test.count > 0) {
		k_mutex_unlock(&test_lock);
		k_work_schedule_for_queue(&zwave_app_workq, &test_work, K_MSEC(TEST_PAUSE_MS));
		return;
	}
	test.status = test.acked > 0 ? TEST_SUCCESS : TEST_FAILED;
	ctx = (struct zwave_cc_ctx){.src = test.requester, .sec = test.sec};
	test_report(report);
	k_mutex_unlock(&test_lock);
	zwave_cc_reply(&ctx, report, sizeof(report));
}

static enum zwave_cc_status handle(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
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
		if (len < 6 || !IN_RANGE(data[2], 1, ZWAVE_NODE_ID_MAX) ||
		    data[3] > POWER_MINUS_9DBM || sys_get_be16(&data[4]) == 0 || ctx->group) {
			return ZWAVE_CC_FAIL;
		}
		k_mutex_lock(&test_lock, K_FOREVER);
		if (test.status == TEST_IN_PROGRESS) {
			k_mutex_unlock(&test_lock);
			return ZWAVE_CC_FAIL;
		}
		test.requester = ctx->src;
		test.sec = ctx->sec;
		test.node = data[2];
		test.level = data[3];
		test.count = sys_get_be16(&data[4]);
		test.acked = 0;
		test.status = TEST_IN_PROGRESS;
		k_mutex_unlock(&test_lock);
		k_work_schedule_for_queue(&zwave_app_workq, &test_work, K_NO_WAIT);
		return ZWAVE_CC_SUCCESS;
	case POWERLEVEL_TEST_NODE_GET: {
		uint8_t report[6];

		k_mutex_lock(&test_lock, K_FOREVER);
		test_report(report);
		k_mutex_unlock(&test_lock);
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
	k_mutex_lock(&test_lock, K_FOREVER);
	/* Ends a test that runs. */
	memset(&test, 0, sizeof(test));
	k_mutex_unlock(&test_lock);
}

ZWAVE_CC_DEFINE(zwave_cc_powerlevel, .cc = ZWAVE_CC_POWERLEVEL, .version = 1, .in_nif = true,
		.handle = handle, .reset = reset);
