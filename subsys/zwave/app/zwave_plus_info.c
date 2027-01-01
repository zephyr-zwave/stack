/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave Plus Info Command Class, version 2 (5046 clause 3.2.53).
 */

#include <zephyr/sys/byteorder.h>

#include "app_internal.h"

/** Z-Wave Plus Info Get. */
#define ZWAVEPLUS_INFO_GET    0x01
/** Z-Wave Plus Info Report. */
#define ZWAVEPLUS_INFO_REPORT 0x02
/** Z-Wave Plus Version of a node after the Device Type v2 Specification. */
#define ZWAVEPLUS_VERSION_2   0x02
/** Node Type: Z-Wave Plus node (5046 Table 3.201). */
#define NODE_TYPE_ZWAVEPLUS   0x00

static enum zwave_cc_status handle(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
{
	const struct zwave_app_info *info = zwave_app_get_info();
	uint8_t report[9] = {ZWAVE_CC_ZWAVEPLUS_INFO, ZWAVEPLUS_INFO_REPORT, ZWAVEPLUS_VERSION_2,
			     info->role_type, NODE_TYPE_ZWAVEPLUS};

	ARG_UNUSED(len);

	if (data[1] != ZWAVEPLUS_INFO_GET) {
		return ZWAVE_CC_NO_SUPPORT;
	}
	sys_put_be16(info->installer_icon, &report[5]);
	sys_put_be16(info->user_icon, &report[7]);
	zwave_cc_reply(ctx, report, sizeof(report));

	return ZWAVE_CC_SUCCESS;
}

ZWAVE_CC_DEFINE(zwave_cc_zwave_plus_info, .cc = ZWAVE_CC_ZWAVEPLUS_INFO, .version = 2,
		.in_nif = true, .insecure = true, .handle = handle);
