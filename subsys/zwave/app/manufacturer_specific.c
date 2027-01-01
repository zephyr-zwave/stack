/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Manufacturer Specific Command Class, version 2 (5046 clauses 3.2.30 and 3.2.31).
 */

#include <zephyr/drivers/hwinfo.h>
#include <zephyr/sys/byteorder.h>

#include "app_internal.h"

/** Manufacturer Specific Get. */
#define MANUFACTURER_SPECIFIC_GET    0x04
/** Manufacturer Specific Report. */
#define MANUFACTURER_SPECIFIC_REPORT 0x05
/** Device Specific Get. */
#define DEVICE_SPECIFIC_GET          0x06
/** Device Specific Report. */
#define DEVICE_SPECIFIC_REPORT       0x07
/** Device Specific Report: Device ID Type field. */
#define DEVICE_ID_TYPE               GENMASK(2, 0)
/** Device Specific Report: Device ID Data Format field. */
#define DEVICE_ID_FORMAT             GENMASK(7, 5)
/** Device Specific Report: Device ID Data Length field. */
#define DEVICE_ID_LENGTH             GENMASK(4, 0)
/** Device ID Type: Serial Number (5046 Table 3.125). */
#define DEVICE_ID_TYPE_SERIAL        1
/** Device ID Data Format: binary (5046 Table 3.127). */
#define DEVICE_ID_FORMAT_BINARY      1
/** Longest Device ID Data. */
#define DEVICE_ID_MAX_LEN            DEVICE_ID_LENGTH
/** Octets before the Device ID Data. */
#define DEVICE_SPECIFIC_HDR_LEN      4

bool zwave_ms_plain_get(const struct zwave_cc_ctx *ctx, const uint8_t *data)
{
	return ctx->sec == ZWAVE_SEC_NONE && !ctx->group && zwave_highest_sec() == ZWAVE_SEC_S0 &&
	       data[0] == ZWAVE_CC_MANUFACTURER_SPECIFIC && data[1] == MANUFACTURER_SPECIFIC_GET;
}

static enum zwave_cc_status handle(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
{
	const struct zwave_app_info *info = zwave_app_get_info();

	ARG_UNUSED(len);

	switch (data[1]) {
	case MANUFACTURER_SPECIFIC_GET: {
		uint8_t report[8] = {ZWAVE_CC_MANUFACTURER_SPECIFIC, MANUFACTURER_SPECIFIC_REPORT};

		sys_put_be16(info->manufacturer_id, &report[2]);
		sys_put_be16(info->product_type_id, &report[4]);
		sys_put_be16(info->product_id, &report[6]);
		zwave_cc_reply(ctx, report, sizeof(report));
		return ZWAVE_CC_SUCCESS;
	}
	case DEVICE_SPECIFIC_GET: {
		/* Whatever type is asked for, the chip's serial number is returned. */
		uint8_t report[DEVICE_SPECIFIC_HDR_LEN + DEVICE_ID_MAX_LEN] = {
			ZWAVE_CC_MANUFACTURER_SPECIFIC, DEVICE_SPECIFIC_REPORT,
			FIELD_PREP(DEVICE_ID_TYPE, DEVICE_ID_TYPE_SERIAL)};
		ssize_t n =
			hwinfo_get_device_id(&report[DEVICE_SPECIFIC_HDR_LEN], DEVICE_ID_MAX_LEN);

		if (n <= 0) {
			return ZWAVE_CC_FAIL;
		}
		report[3] = FIELD_PREP(DEVICE_ID_FORMAT, DEVICE_ID_FORMAT_BINARY) |
			    FIELD_PREP(DEVICE_ID_LENGTH, n);
		zwave_cc_reply(ctx, report, DEVICE_SPECIFIC_HDR_LEN + n);
		return ZWAVE_CC_SUCCESS;
	}
	default:
		return ZWAVE_CC_NO_SUPPORT;
	}
}

ZWAVE_CC_DEFINE(zwave_cc_manufacturer_specific, .cc = ZWAVE_CC_MANUFACTURER_SPECIFIC, .version = 2,
		.in_nif = true, .handle = handle);
