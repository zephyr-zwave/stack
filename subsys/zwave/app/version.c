/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Version Command Class, version 3 (5046 clauses 3.2.45 and 3.2.46).
 */

#include "app_internal.h"

/** Version Get. */
#define VERSION_GET                0x11
/** Version Report. */
#define VERSION_REPORT             0x12
/** Version Command Class Get. */
#define VERSION_CC_GET             0x13
/** Version Command Class Report. */
#define VERSION_CC_REPORT          0x14
/** Version Capabilities Get. */
#define VERSION_CAPABILITIES_GET   0x15
/** Version Capabilities Report. */
#define VERSION_CAPABILITIES_REPORT 0x16
/** Version Capabilities Report: Version Get supported. */
#define CAPABILITY_V               BIT(0)
/** Version Capabilities Report: Version Command Class Get supported. */
#define CAPABILITY_CC              BIT(1)
/** Z-Wave Library Type: Routing End Node (5046 Table 3.166). */
#define LIBRARY_ROUTING_END_NODE   0x06
/** Version of this protocol stack, advertised as Z-Wave Protocol Version. */
#define PROTOCOL_VERSION           0
/** Sub version of this protocol stack. */
#define PROTOCOL_SUB_VERSION       1

static enum zwave_cc_status handle(const struct zwave_cc_ctx *ctx, const uint8_t *data,
				   uint8_t len)
{
	const struct zwave_app_info *info = zwave_app_get_info();

	switch (data[1]) {
	case VERSION_GET: {
		/* Only Firmware 0: no Firmware Targets follow. */
		const uint8_t report[] = {ZWAVE_CC_VERSION, VERSION_REPORT,
					  LIBRARY_ROUTING_END_NODE, PROTOCOL_VERSION,
					  PROTOCOL_SUB_VERSION, info->fw_version,
					  info->fw_sub_version, info->hw_version, 0};

		zwave_cc_reply(ctx, report, sizeof(report));
		return ZWAVE_CC_SUCCESS;
	}
	case VERSION_CC_GET: {
		const struct zwave_cc *cc;

		if (len < 3) {
			return ZWAVE_CC_FAIL;
		}
		cc = zwave_cc_find(data[2]);

		const uint8_t report[] = {ZWAVE_CC_VERSION, VERSION_CC_REPORT, data[2],
					  cc != NULL ? cc->version : 0};

		zwave_cc_reply(ctx, report, sizeof(report));
		return ZWAVE_CC_SUCCESS;
	}
	case VERSION_CAPABILITIES_GET: {
		/* No Version Z-Wave Software Get. */
		const uint8_t report[] = {ZWAVE_CC_VERSION, VERSION_CAPABILITIES_REPORT,
					  CAPABILITY_V | CAPABILITY_CC};

		zwave_cc_reply(ctx, report, sizeof(report));
		return ZWAVE_CC_SUCCESS;
	}
	default:
		return ZWAVE_CC_NO_SUPPORT;
	}
}

ZWAVE_CC_DEFINE(zwave_cc_version, .cc = ZWAVE_CC_VERSION, .version = 3, .in_nif = true,
		.handle = handle);
