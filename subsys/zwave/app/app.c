/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave application layer core: command dispatch, Supervision (5046 clause 4.2.9),
 *	  Lifeline reports (5046 clause 7.2.6.3.2) and Device Reset Locally (5046 clause 3.2.14).
 */

#include <errno.h>
#include <string.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include "app_internal.h"

LOG_MODULE_REGISTER(zwave_app, CONFIG_ZWAVE_APP_LOG_LEVEL);

/** Supervision Get (5046 clause 4.2.8.3). */
#define SUPERVISION_GET         0x01
/** Supervision Report. */
#define SUPERVISION_REPORT      0x02
/** Supervision Get: Session ID. */
#define SUPERVISION_SESSION_ID  GENMASK(5, 0)
/** Supervision Get: octets before the encapsulated command. */
#define SUPERVISION_GET_HDR_LEN 4
/** Device Reset Locally Notification (5046 clause 3.2.14.1). */
#define DRL_NOTIFICATION        0x01
/** Session record flag: a session was seen from this source. */
#define SESSION_SEEN            BIT(7)
/** Session record flag: it came by multicast. */
#define SESSION_GROUP           BIT(6)

K_THREAD_STACK_DEFINE(zwave_app_stack, CONFIG_ZWAVE_APP_THREAD_STACK_SIZE);
struct k_work_q zwave_app_workq;

/** The node's network layer. */
static struct zwave_nwk nwk;
/** What the node is. */
static const struct zwave_app_info *app_info;
/** Application callbacks. */
static const struct zwave_app_cb *app_cb;
/** What the network layer advertises. */
static struct zwave_nwk_node_info nif;
/** Command Classes in the Node Information Frame. */
static uint8_t nif_ccs[ZWAVE_NWK_MAX_NIF_CCS];

/** Last Supervision session per source: Session ID and SESSION_* flags. */
static uint8_t last_session[ZWAVE_NODE_ID_MAX + 1];
/** Status returned for @ref last_session. */
static uint8_t last_status[ZWAVE_NODE_ID_MAX + 1];

const struct zwave_app_info *zwave_app_get_info(void)
{
	return app_info;
}

const struct zwave_app_cb *zwave_app_get_cb(void)
{
	return app_cb;
}

struct zwave_nwk *zwave_app_nwk(void)
{
	return &nwk;
}

const struct zwave_cc *zwave_cc_find(uint8_t cc)
{
	STRUCT_SECTION_FOREACH(zwave_cc, c) {
		if (c->cc == cc) {
			return c;
		}
	}

	return NULL;
}

void zwave_cc_reply(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
{
	int ret;

	if (ctx->group) {
		return;
	}
	ret = zwave_cc_send(ctx->src, data, len);
	if (ret != 0) {
		LOG_WRN("response to %u failed: %d", ctx->src, ret);
	}
}

void zwave_cc_lifeline_report(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
{
	size_t n;
	const struct zwave_assoc_dest *d = zwave_assoc_lifeline(&n);

	/* Nothing after multicast; nothing back to a sole Lifeline destination that sent it. */
	if (ctx != NULL && (ctx->group || (n == 1 && d[0].node == ctx->src))) {
		return;
	}
	for (size_t i = 0; i < n; i++) {
		int ret = zwave_assoc_send(&d[i], data, len);

		if (ret != 0) {
			LOG_WRN("lifeline report to %u failed: %d", d[i].node, ret);
		}
	}
}

enum zwave_cc_status zwave_cc_dispatch(const struct zwave_cc_ctx *ctx, const uint8_t *data,
				       uint8_t len)
{
	const struct zwave_cc *cc;

	if (len < 2) {
		return ZWAVE_CC_NO_SUPPORT;
	}
	cc = zwave_cc_find(data[0]);
	if (cc == NULL || cc->handle == NULL) {
		return ZWAVE_CC_NO_SUPPORT;
	}

	return cc->handle(ctx, data, len);
}

/** Supervision Get: run the encapsulated command once per session and report its status. */
static enum zwave_cc_status supervision_handle(const struct zwave_cc_ctx *ctx,
					       const uint8_t *data, uint8_t len)
{
	uint8_t sid, inner_len, status;
	uint8_t seen;

	if (data[1] != SUPERVISION_GET || len < SUPERVISION_GET_HDR_LEN) {
		return ZWAVE_CC_NO_SUPPORT;
	}
	sid = FIELD_GET(SUPERVISION_SESSION_ID, data[2]);
	inner_len = data[3];
	if (inner_len == 0 || inner_len > len - SUPERVISION_GET_HDR_LEN) {
		return ZWAVE_CC_NO_SUPPORT;
	}

	seen = last_session[ctx->src];
	if ((seen & SESSION_SEEN) && FIELD_GET(SUPERVISION_SESSION_ID, seen) == sid &&
	    !ctx->group) {
		/* A singlecast duplicate is ignored; a follow-up of a multicast gets the status. */
		if (!(seen & SESSION_GROUP)) {
			return ZWAVE_CC_SUCCESS;
		}
		status = last_status[ctx->src];
	} else {
		status = zwave_cc_dispatch(ctx, &data[SUPERVISION_GET_HDR_LEN], inner_len);
	}
	last_session[ctx->src] = SESSION_SEEN | (ctx->group ? SESSION_GROUP : 0) | sid;
	last_status[ctx->src] = status;

	/* Instant operations: never WORKING, so no status updates and a zero Duration. */
	const uint8_t report[] = {ZWAVE_CC_SUPERVISION, SUPERVISION_REPORT, sid, status, 0};

	zwave_cc_reply(ctx, report, sizeof(report));

	return ZWAVE_CC_SUCCESS;
}

ZWAVE_CC_DEFINE(zwave_cc_supervision, .cc = ZWAVE_CC_SUPERVISION, .version = 2, .in_nif = true,
		.handle = supervision_handle);

/* Only sent, never received. */
ZWAVE_CC_DEFINE(zwave_cc_device_reset_locally, .cc = ZWAVE_CC_DEVICE_RESET_LOCALLY,
		.version = 1, .in_nif = true, .lifeline_cmd = DRL_NOTIFICATION);

/** Network layer frame callback. */
static void on_rx(struct zwave_nwk *n, const struct zwave_nwk_rx *rx)
{
	const struct zwave_cc_ctx ctx = {.src = rx->src, .group = rx->group};

	ARG_UNUSED(n);

	if (rx->src > ZWAVE_NODE_ID_MAX) {
		return;
	}
	(void)zwave_cc_dispatch(&ctx, rx->data, rx->len);
}

/** Return every command class to factory default. */
static void reset_ccs(void)
{
	STRUCT_SECTION_FOREACH(zwave_cc, c) {
		if (c->reset != NULL) {
			c->reset();
		}
	}
	memset(last_session, 0, sizeof(last_session));
}

/** Network layer event callback. */
static void on_event(struct zwave_nwk *n, enum zwave_nwk_event event)
{
	ARG_UNUSED(n);

	if (event == ZWAVE_NWK_EVT_EXCLUDED) {
		reset_ccs();
		zwave_store_lifeline();
	}
	if (event != ZWAVE_NWK_EVT_LEARN_TIMEOUT) {
		zwave_store_nwk();
	}
	if (app_cb->event != NULL) {
		app_cb->event(event);
	}
}

static const struct zwave_nwk_cb nwk_cb = {.rx = on_rx, .event = on_event};

int zwave_app_init(const struct device *radio, const struct zwave_app_info *info,
		   const struct zwave_app_cb *cb)
{
	static bool workq_started;
	size_t n = 0;
	int ret;

	app_info = info;
	app_cb = cb;

	/* Z-Wave Plus Info first (5046 clause 3.2.53.1.1). */
	nif_ccs[n++] = ZWAVE_CC_ZWAVEPLUS_INFO;
	STRUCT_SECTION_FOREACH(zwave_cc, c) {
		if (c->in_nif && c->cc != ZWAVE_CC_ZWAVEPLUS_INFO && n < ARRAY_SIZE(nif_ccs)) {
			nif_ccs[n++] = c->cc;
		}
	}
	nif = (struct zwave_nwk_node_info){
		.generic = info->generic,
		.specific = info->specific,
		.cmd_classes = nif_ccs,
		.cmd_classes_len = n,
	};

	if (!workq_started) {
		const struct k_work_queue_config cfg = {.name = "zwave_app"};

		k_work_queue_start(&zwave_app_workq, zwave_app_stack,
				   K_THREAD_STACK_SIZEOF(zwave_app_stack),
				   CONFIG_ZWAVE_APP_THREAD_PRIORITY, &cfg);
		workq_started = true;
	}
	reset_ccs();
	ret = zwave_store_init();
	if (ret != 0) {
		return ret;
	}

	return zwave_nwk_init(&nwk, radio, &nif, &nwk_cb);
}

int zwave_app_start(uint32_t home_id, uint8_t node_id)
{
	return zwave_nwk_start(&nwk, home_id, node_id);
}

int zwave_app_learn_mode(bool on)
{
	return zwave_nwk_learn_mode(&nwk, on);
}

int zwave_app_reset_locally(void)
{
	static const uint8_t notification[] = {ZWAVE_CC_DEVICE_RESET_LOCALLY, DRL_NOTIFICATION};
	int ret;

	if (zwave_nwk_node_id(&nwk) != 0) {
		zwave_cc_lifeline_report(NULL, notification, sizeof(notification));
	}
	reset_ccs();
	ret = zwave_nwk_start(&nwk, 0, 0);
	zwave_store_lifeline();
	zwave_store_nwk();

	return ret;
}
