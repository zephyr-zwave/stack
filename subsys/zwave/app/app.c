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

/** Longest held report: an Indicator Report of three properties. */
#define HELD_REPORT_MAX 16

/**
 * Lifeline report of the last command that came by multicast. It may only go out once the
 * singlecast follow-up came (5046 clause 7.2.6.3.2).
 */
static struct {
	/** Node that sent the multicast. */
	uint8_t src;
	/** Length of @ref data, 0 if there is none. */
	uint8_t len;
	/** The report. */
	uint8_t data[HELD_REPORT_MAX];
} held;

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
	ret = zwave_cc_send(ctx->src, ctx->sec, data, len);
	if (ret != 0) {
		LOG_WRN("response to %u failed: %d", ctx->src, ret);
	}
}

void zwave_cc_lifeline_report(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
{
	size_t n;
	const struct zwave_assoc_dest *d = zwave_assoc_lifeline(&n);

	if (ctx != NULL && ctx->group) {
		/* Nothing after multicast, until its follow-up. */
		__ASSERT_NO_MSG(len <= sizeof(held.data));
		held.src = ctx->src;
		held.len = MIN(len, sizeof(held.data));
		memcpy(held.data, data, held.len);
		return;
	}
	if (held.data[0] == data[0]) {
		/* The held report of this command class is outdated, or is this one. */
		held.len = 0;
	}
	/* Nothing back to a sole Lifeline destination that sent the command. */
	if (ctx != NULL && n == 1 && d[0].node == ctx->src) {
		return;
	}
	for (size_t i = 0; i < n; i++) {
		int ret = zwave_assoc_send(&d[i], data, len);

		if (ret != 0) {
			LOG_WRN("lifeline report to %u failed: %d", d[i].node, ret);
		}
	}
}

int zwave_cc_send(uint8_t dst, uint8_t sec, const uint8_t *data, uint8_t len)
{
	if (sec == ZWAVE_SEC_NONE) {
		return zwave_ts_send(dst, data, len);
	}
	if (sec == ZWAVE_SEC_S0) {
		return zwave_s0_send(dst, data, len);
	}

	return zwave_s2_send(dst, sec, data, len);
}

uint8_t zwave_highest_sec(void)
{
	uint8_t sec = zwave_s2_highest();

	/* Any S2 class is above S0. */
	return sec == ZWAVE_SEC_NONE && zwave_s0_granted() ? ZWAVE_SEC_S0 : sec;
}

bool zwave_cc_supported_at(uint8_t sec)
{
	/* A lock works with S2 Access Control or S0 only (5046 clause 7.2.6.8.3). */
	if (IS_ENABLED(CONFIG_ZWAVE_APP_DOOR_LOCK) && sec != ZWAVE_SEC_S2_ACCESS &&
	    sec != ZWAVE_SEC_S0) {
		return false;
	}

	return sec == zwave_highest_sec();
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
	if (!cc->insecure && !zwave_cc_supported_at(ctx->sec) && !zwave_ms_plain_get(ctx, data)) {
		return ZWAVE_CC_NO_SUPPORT;
	}

	return cc->handle(ctx, data, len);
}

/** Supervision Get: run the encapsulated command once per session and report its status. */
static enum zwave_cc_status supervision_handle(const struct zwave_cc_ctx *ctx, const uint8_t *data,
					       uint8_t len)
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
		if (held.len != 0 && held.src == ctx->src) {
			zwave_cc_lifeline_report(ctx, held.data, held.len);
		}
	} else {
		if (ctx->group) {
			held.len = 0;
		}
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
		.insecure = true, .handle = supervision_handle);

/* Only sent, never received. */
ZWAVE_CC_DEFINE(zwave_cc_device_reset_locally, .cc = ZWAVE_CC_DEVICE_RESET_LOCALLY, .version = 1,
		.in_nif = true, .lifeline_cmds = {DRL_NOTIFICATION});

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
	held.len = 0;
}

void zwave_app_security_changed(void)
{
	bool secure = !zwave_cc_supported_at(ZWAVE_SEC_NONE);
	size_t n = 0;

	/* Z-Wave Plus Info first (5046 clause 3.2.53.1.1); once secure, and in a lock, only
	 * the always non-secure command classes (5046 clauses 2.1.4.3 and 7.2.6.8.3).
	 */
	nif_ccs[n++] = ZWAVE_CC_ZWAVEPLUS_INFO;
	STRUCT_SECTION_FOREACH(zwave_cc, c) {
		if (c->in_nif && c->cc != ZWAVE_CC_ZWAVEPLUS_INFO && (!secure || c->insecure) &&
		    n < ARRAY_SIZE(nif_ccs)) {
			nif_ccs[n++] = c->cc;
		}
	}
	nif.cmd_classes_len = n;
}

/** Network layer event callback. */
static void on_event(struct zwave_nwk *n, enum zwave_nwk_event event)
{
	ARG_UNUSED(n);

	if (event == ZWAVE_NWK_EVT_EXCLUDED) {
		reset_ccs();
		zwave_app_security_changed();
		zwave_store_lifeline();
		zwave_store_s2();
	} else if (event == ZWAVE_NWK_EVT_INCLUDED) {
		if (!zwave_ss_included()) {
			/* SmartStart is S2 only. */
			zwave_s0_included();
		}
		zwave_s2_included();
	}
	if (event != ZWAVE_NWK_EVT_LEARN_TIMEOUT) {
		zwave_store_nwk();
	}
	if (app_cb->event != NULL) {
		app_cb->event(event);
	}
}

/** Answers to network commands that came S2 encrypted (Network Layer Security). */
static int secure_send(struct zwave_nwk *n, uint8_t dst, const uint8_t *data, uint8_t len)
{
	ARG_UNUSED(n);

	return zwave_s2_send(dst, zwave_s2_highest(), data, len);
}

static const struct zwave_nwk_cb nwk_cb = {
	.rx = on_rx,
	.event = on_event,
	.secure_send = secure_send,
};

/** Network commands that came S2 encrypted go to the network layer (5046 clause 4.2.7). */
static enum zwave_cc_status protocol_handle(const struct zwave_cc_ctx *ctx, const uint8_t *data,
					    uint8_t len)
{
	if (ctx->group) {
		return ZWAVE_CC_NO_SUPPORT;
	}
	zwave_nwk_secure_rx(&nwk, ctx->src, data, len);

	return ZWAVE_CC_SUCCESS;
}

/* Only reached S2 encrypted at the highest class: the network layer handles the rest. */
ZWAVE_CC_DEFINE(zwave_cc_protocol, .cc = ZWAVE_CC_PROTOCOL, .handle = protocol_handle);

int zwave_app_init(const struct device *radio, const struct zwave_app_info *info,
		   const struct zwave_app_cb *cb)
{
	static bool workq_started;
	int ret;

	app_info = info;
	app_cb = cb;
	nif.generic = info->generic;
	nif.specific = info->specific;
	nif.cmd_classes = nif_ccs;
	nif.fl_interval_ms = info->fl_interval_ms;

	if (!workq_started) {
		const struct k_work_queue_config cfg = {.name = "zwave_app"};

		k_work_queue_start(&zwave_app_workq, zwave_app_stack,
				   K_THREAD_STACK_SIZEOF(zwave_app_stack),
				   CONFIG_ZWAVE_APP_THREAD_PRIORITY, &cfg);
		workq_started = true;
	}
	reset_ccs();
	zwave_app_security_changed();
	ret = zwave_store_init();
	if (ret != 0) {
		return ret;
	}

	/* Initializing again: no SmartStart timer may still run. */
	zwave_nwk_smart_start_stop(&nwk);

	return zwave_nwk_init(&nwk, radio, &nif, &nwk_cb);
}

int zwave_app_start(uint32_t home_id, uint8_t node_id)
{
	int ret = zwave_s2_start();

	if (ret != 0) {
		return ret;
	}
	zwave_app_security_changed();

	return zwave_nwk_start(&nwk, home_id, node_id);
}

int zwave_app_learn_mode(bool on)
{
	if (on) {
		zwave_ss_classic_learn();
	}
	return zwave_nwk_learn_mode(&nwk, on);
}

void zwave_app_leave(void)
{
	reset_ccs();
	zwave_app_security_changed();
	(void)zwave_nwk_start(&nwk, 0, 0);
	zwave_store_lifeline();
	zwave_store_nwk();
	zwave_store_s2();
	if (app_cb->event != NULL) {
		app_cb->event(ZWAVE_NWK_EVT_EXCLUDED);
	}
}

/** Device Reset Locally, run on the application work queue. */
static struct {
	struct k_work work;
	struct k_sem done;
	int ret;
} drl;

static int reset_locally(void)
{
	static const uint8_t notification[] = {ZWAVE_CC_DEVICE_RESET_LOCALLY, DRL_NOTIFICATION};
	const struct zwave_assoc_dest *d;
	size_t n;
	int ret;

	d = zwave_assoc_lifeline(&n);
	for (size_t i = 0; i < n && zwave_nwk_node_id(&nwk) != 0; i++) {
		/* The last message: nobody is left to repeat it if the peer lost our SPAN. */
		zwave_s2_resync(d[i].node);
		ret = zwave_assoc_send(&d[i], notification, sizeof(notification));
		if (ret != 0) {
			LOG_WRN("reset notification to %u failed: %d", d[i].node, ret);
		}
		zwave_s2_flush();
		zwave_s0_flush();
	}
	reset_ccs();
	zwave_app_security_changed();
	ret = zwave_nwk_start(&nwk, 0, 0);
	zwave_store_lifeline();
	zwave_store_nwk();
	zwave_store_s2();

	return ret;
}

static void reset_locally_work(struct k_work *work)
{
	ARG_UNUSED(work);

	drl.ret = reset_locally();
	k_sem_give(&drl.done);
}

int zwave_app_reset_locally(void)
{
	if (k_current_get() == k_work_queue_thread_get(&zwave_app_workq)) {
		return reset_locally();
	}
	/* The work queue's stack fits S2 encryption. */
	k_work_init(&drl.work, reset_locally_work);
	k_sem_init(&drl.done, 0, 1);
	k_work_submit_to_queue(&zwave_app_workq, &drl.work);
	k_sem_take(&drl.done, K_FOREVER);

	return drl.ret;
}
