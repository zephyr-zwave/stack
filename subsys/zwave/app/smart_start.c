/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief SmartStart for the joining node (5006 clause 4.5.4.3) and its QR code (5044).
 */

#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <psa/crypto.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>

#include "app_internal.h"

LOG_MODULE_DECLARE(zwave_app, CONFIG_ZWAVE_APP_LOG_LEVEL);

/** NWI and Auth HomeIDs: bits 7 and 6 of the first byte set (5006 Figures 4.11 and 4.12)... */
#define HOME_ID_SET     0xC0000000U
/** ...and bit 0 of the last byte cleared. */
#define HOME_ID_CLEAR   BIT(0)
/** DSK bytes 9..12 make the NWI HomeID. */
#define DSK_NWI_OFFSET  8
/** DSK bytes 13..16 make the Auth HomeID. */
#define DSK_AUTH_OFFSET 12
/** QR code: Lead-in "Z" (5044 Table 1). */
#define QR_LEAD_IN      90
/** QR code: Version 1, a SmartStart device. */
#define QR_VERSION      1
/** QR code: Lead-in, Version and Checksum digits. */
#define QR_HEAD_LEN     9
/** QR TLV TypeCritical of ProductType: type 0, not critical (5043). */
#define QR_PRODUCT_TYPE 0x00
/** QR TLV TypeCritical of ProductID: type 1, not critical. */
#define QR_PRODUCT_ID   0x02
/** QR TLV TypeCritical of Supported Protocols: type 4, not critical. */
#define QR_PROTOCOLS    0x08
/** Its digits. */
#define QR_U8_DIGITS    2
/** Supported Protocols: Z-Wave and Z-Wave Long Range (5043). */
#define QR_BOTH         0x03
/** Digits of a 16-bit value. */
#define QR_U16_DIGITS   5
/** SHA-1 hash length. */
#define SHA1_LEN        20

/** SmartStart Learn Mode is on. */
static bool learning;
/** The node was included by SmartStart: S2 bootstrapping must succeed (5006 4.5.4.3.6). */
static bool included;

static void leave_work_fn(struct k_work *work);

/** Leaves the network after an unsuccessful SmartStart inclusion. */
static K_WORK_DEFINE(leave_work, leave_work_fn);

static uint32_t derived_home_id(const uint8_t *p)
{
	return (sys_get_be32(p) | HOME_ID_SET) & ~HOME_ID_CLEAR;
}

int zwave_app_smart_start(void)
{
	uint8_t dsk[ZWAVE_DSK_LEN];
	int ret = zwave_app_dsk(dsk);

	if (ret != 0) {
		return ret;
	}
	learning = zwave_nwk_node_id(zwave_app_nwk()) == ZWAVE_NODE_ID_UNINIT;

	return zwave_nwk_smart_start(zwave_app_nwk(), derived_home_id(&dsk[DSK_NWI_OFFSET]),
				     derived_home_id(&dsk[DSK_AUTH_OFFSET]));
}

void zwave_ss_classic_learn(void)
{
	learning = false;
}

bool zwave_ss_included(void)
{
	/* Long Range has no other inclusion (5006 clause 6.5.4). */
	included = learning || zwave_nwk_node_id(zwave_app_nwk()) >= ZWAVE_NODE_ID_LR_MIN;
	learning = false;

	return included;
}

static void leave_work_fn(struct k_work *work)
{
	int ret;

	ARG_UNUSED(work);

	LOG_WRN("SmartStart inclusion unsuccessful: leaving the network");
	zwave_app_leave();
	ret = zwave_app_smart_start();
	if (ret != 0) {
		LOG_ERR("SmartStart restart failed: %d", ret);
	}
}

void zwave_app_s2_result(bool ok)
{
	if (!included) {
		return;
	}
	included = false;
	if (!ok) {
		/* Leave and return to SmartStart Learn Mode (5006 clause 4.5.4.3.6). */
		k_work_submit_to_queue(&zwave_app_workq, &leave_work);
	}
}

int zwave_qr_encode(const uint8_t dsk[ZWAVE_DSK_LEN], uint8_t keys,
		    const struct zwave_app_info *info, char *out, size_t size)
{
	uint8_t hash[SHA1_LEN];
	size_t n = QR_HEAD_LEN, hash_len;
	int ret;

	if (size < ZWAVE_QR_CODE_LEN + 1) {
		return -ENOMEM;
	}
	n += snprintf(&out[n], size - n, "%03u", keys);
	for (size_t i = 0; i < ZWAVE_DSK_LEN; i += sizeof(uint16_t)) {
		n += snprintf(&out[n], size - n, "%05u", sys_get_be16(&dsk[i]));
	}
	/* ProductType: Device Type, then Installer Icon Type (5043). */
	n += snprintf(&out[n], size - n, "%02u%02u%05u%05u", QR_PRODUCT_TYPE, 2 * QR_U16_DIGITS,
		      (info->generic << 8) | info->specific, info->installer_icon);
	/* ProductID: Manufacturer ID, Product Type, Product ID, Application Version. */
	n += snprintf(&out[n], size - n, "%02u%02u%05u%05u%05u%05u", QR_PRODUCT_ID,
		      4 * QR_U16_DIGITS, info->manufacturer_id, info->product_type_id,
		      info->product_id, (info->fw_version << 8) | info->fw_sub_version);
	if (IS_ENABLED(CONFIG_ZWAVE_NWK_LR)) {
		n += snprintf(&out[n], size - n, "%02u%02u%02u", QR_PROTOCOLS, QR_U8_DIGITS,
			      QR_BOTH);
	}

	/* Checksum: the first two bytes of the SHA-1 of the digits that follow it. */
	ret = psa_hash_compute(PSA_ALG_SHA_1, (const uint8_t *)&out[QR_HEAD_LEN], n - QR_HEAD_LEN,
			       hash, sizeof(hash), &hash_len);
	if (ret != PSA_SUCCESS) {
		return -EIO;
	}
	/* Write the head last: snprintf ends it with a NUL over the first body digit. */
	{
		char head[QR_HEAD_LEN + 1];

		snprintf(head, sizeof(head), "%02u%02u%05u", QR_LEAD_IN, QR_VERSION,
			 sys_get_be16(hash));
		memcpy(out, head, QR_HEAD_LEN);
	}

	return n;
}

int zwave_app_qr_code(char *buf, size_t size)
{
	uint8_t dsk[ZWAVE_DSK_LEN];
	int ret = zwave_app_dsk(dsk);

	if (ret != 0) {
		return ret;
	}

	return zwave_qr_encode(dsk, CONFIG_ZWAVE_APP_S2_KEYS, zwave_app_get_info(), buf, size);
}
