/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Keeps the HomeID, NodeID, return routes, Lifeline and a firmware waiting for activation
 *	  across reboots, in settings under "zwave/".
 */

#include <errno.h>
#include <string.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>

#include "app_internal.h"

LOG_MODULE_DECLARE(zwave_app, CONFIG_ZWAVE_APP_LOG_LEVEL);

/** HomeID and NodeID, as stored. */
struct stored_id {
	uint32_t home_id;
	uint16_t node_id;
} __packed;
/** Its size before Long Range, whose NodeIDs do not fit a byte; the same, less the high byte. */
#define STORED_ID_OLD_SIZE (sizeof(struct stored_id) - 1)
BUILD_ASSERT(IS_ENABLED(CONFIG_LITTLE_ENDIAN));

/** What was last stored or loaded; zwave_app_resume() applies it. */
static struct stored_id id;
static struct zwave_nwk_routes routes;
static struct zwave_assoc_dest lifeline[CONFIG_ZWAVE_APP_LIFELINE_NODES];
static size_t lifeline_len;

static int load(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg)
{
	void *dst;
	size_t size = len;
	ssize_t ret;
#if defined(CONFIG_ZWAVE_APP_FIRMWARE_UPDATE)
	uint16_t fw_checksum;
#endif

	if (settings_name_steq(key, "id", NULL)) {
		dst = &id;
		id.node_id = 0;
		size = len == STORED_ID_OLD_SIZE ? STORED_ID_OLD_SIZE : sizeof(id);
	} else if (settings_name_steq(key, "routes", NULL)) {
		dst = &routes;
		size = sizeof(routes);
#if defined(CONFIG_ZWAVE_APP_S2)
	} else if (settings_name_steq(key, "s2", NULL)) {
		dst = zwave_s2_stored();
		size = sizeof(struct zwave_s2_stored);
	} else if (settings_name_steq(key, "nls", NULL)) {
		dst = zwave_s2_nls();
		size = sizeof(uint8_t);
#endif
#if defined(CONFIG_ZWAVE_APP_S0)
	} else if (settings_name_steq(key, "s0", NULL)) {
		dst = zwave_s0_stored();
		size = sizeof(struct zwave_s0_stored);
#endif
#if defined(CONFIG_ZWAVE_APP_FIRMWARE_UPDATE)
	} else if (settings_name_steq(key, "fw", NULL)) {
		dst = &fw_checksum;
		size = sizeof(fw_checksum);
#endif
#if defined(CONFIG_ZWAVE_APP_WAKE_UP)
	} else if (settings_name_steq(key, "wakeup", NULL)) {
		dst = zwave_wake_up_stored();
		size = sizeof(struct zwave_wake_up_stored);
#endif
#if defined(CONFIG_ZWAVE_APP_NOTIFICATION_SENSOR)
	} else if (settings_name_steq(key, "notify", NULL)) {
		dst = zwave_notification_stored();
		size = sizeof(uint8_t);
#endif
	} else if (settings_name_steq(key, "lifeline", NULL)) {
		dst = lifeline;
		if (len > sizeof(lifeline) || len % sizeof(lifeline[0]) != 0) {
			return -EINVAL;
		}
	} else {
		return -ENOENT;
	}
	/* A size that differs comes from another build: ignored. */
	if (len != size) {
		return -EINVAL;
	}
	ret = read_cb(cb_arg, dst, size);
	if (ret != size) {
		memset(dst, 0, size);
		return ret < 0 ? ret : -EIO;
	}
	if (dst == lifeline) {
		lifeline_len = len / sizeof(lifeline[0]);
	}
#if defined(CONFIG_ZWAVE_APP_FIRMWARE_UPDATE)
	if (dst == &fw_checksum) {
		zwave_fw_restore(fw_checksum);
	}
#endif

	return 0;
}

SETTINGS_STATIC_HANDLER_DEFINE(zwave, "zwave", NULL, load, NULL, NULL);

int zwave_store_init(void)
{
	return settings_subsys_init();
}

static void save(const char *key, const void *value, size_t len)
{
	int ret = settings_save_one(key, value, len);

	if (ret != 0) {
		LOG_ERR("storing %s failed: %d", key, ret);
	}
}

void zwave_store_nwk(void)
{
	struct zwave_nwk *nwk = zwave_app_nwk();

	id.home_id = zwave_nwk_home_id(nwk);
	id.node_id = zwave_nwk_node_id(nwk);
	zwave_nwk_get_routes(nwk, &routes);
	save("zwave/id", &id, sizeof(id));
	save("zwave/routes", &routes, sizeof(routes));
}

void zwave_store_lifeline(void)
{
	const struct zwave_assoc_dest *d = zwave_assoc_lifeline(&lifeline_len);

	memcpy(lifeline, d, lifeline_len * sizeof(*d));
	save("zwave/lifeline", lifeline, lifeline_len * sizeof(*d));
}

void zwave_store_fw(const uint16_t *checksum)
{
	int ret;

	if (checksum != NULL) {
		save("zwave/fw", checksum, sizeof(*checksum));
		return;
	}
	ret = settings_delete("zwave/fw");
	if (ret != 0) {
		LOG_ERR("deleting zwave/fw failed: %d", ret);
	}
}

#if defined(CONFIG_ZWAVE_APP_WAKE_UP)
void zwave_store_wake_up(void)
{
	save("zwave/wakeup", zwave_wake_up_stored(), sizeof(struct zwave_wake_up_stored));
}
#endif

#if defined(CONFIG_ZWAVE_APP_NOTIFICATION_SENSOR)
void zwave_store_notification(void)
{
	save("zwave/notify", zwave_notification_stored(), sizeof(uint8_t));
}
#endif

#if defined(CONFIG_ZWAVE_APP_S2)
void zwave_store_s2(void)
{
	save("zwave/s2", zwave_s2_stored(), sizeof(struct zwave_s2_stored));
	save("zwave/nls", zwave_s2_nls(), sizeof(uint8_t));
#if defined(CONFIG_ZWAVE_APP_S0)
	save("zwave/s0", zwave_s0_stored(), sizeof(struct zwave_s0_stored));
#endif
}
#endif

int zwave_app_resume(void)
{
	struct zwave_nwk *nwk = zwave_app_nwk();
	int ret = zwave_s2_start();

	if (ret != 0) {
		return ret;
	}
	if (id.node_id >= ZWAVE_NODE_ID_LR_MIN && zwave_s2_highest() == ZWAVE_SEC_NONE) {
		/* Restarted before S2 bootstrapping was over: not included (5006 6.5.4.1.4). */
		memset(&id, 0, sizeof(id));
	}
	zwave_app_security_changed();

	zwave_assoc_restore(lifeline, lifeline_len);
	zwave_nwk_set_routes(nwk, &routes);

	return zwave_nwk_start(nwk, id.home_id, id.node_id);
}
