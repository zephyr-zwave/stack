/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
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
#include <zephyr/random/random.h>
#include <zephyr/sys/util.h>

#include "app_internal.h"

LOG_MODULE_REGISTER(zwave_app, CONFIG_ZWAVE_APP_LOG_LEVEL);

/** Supervision Get (5046 clause 4.2.8.3). */
#define SUPERVISION_GET         0x01
/** Supervision Report. */
#define SUPERVISION_REPORT      0x02
/** Supervision Get: Session ID. */
#define SUPERVISION_SESSION_ID  GENMASK(5, 0)
/** Supervision Report: shortest one, up to the Status. */
#define SUPERVISION_REPORT_MIN  4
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

/** Longest Lifeline report: an Indicator Report of three properties. */
#define LIFELINE_REPORT_MAX 16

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
	uint8_t data[LIFELINE_REPORT_MAX];
} held;

/** Kinds of Lifeline reports a node sends, at most: those of a door lock. */
#define LIFELINE_REPORT_KINDS 4
/** Times a supervised report is sent: once and three repetitions (5046 clause 3.2.5.2). */
#define SUPERVISED_TRIES      4
/** How long to wait for the first Supervision Report, in ms; doubled for each repetition. */
#define SUPERVISED_WAIT_MS    1000
/** Session ID of a report that was not sent yet; no real one has this value. */
#define SUPERVISED_UNSENT     0xFF

/** A Lifeline report that was not confirmed by its destination yet. */
struct supervised {
	/** Destination, 0 if the entry is free. */
	uint8_t node;
	/** Session ID it was last sent with, or @ref SUPERVISED_UNSENT. */
	uint8_t sid;
	/** Times it was sent. */
	uint8_t tries;
	/** Length of @ref data. */
	uint8_t len;
	/** Uptime at which to send it next, in ms. */
	int64_t due;
	/** The report. */
	uint8_t data[LIFELINE_REPORT_MAX];
};

/** Unconfirmed Lifeline reports. */
static struct supervised supervised[CONFIG_ZWAVE_APP_LIFELINE_NODES * LIFELINE_REPORT_KINDS];
/** Protects @ref supervised; never held while sending. */
static K_MUTEX_DEFINE(supervised_lock);
/** Session ID of the last Supervision Get sent. */
static uint8_t supervised_sid;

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

/** Send the supervised reports that are due, from the application work queue. */
static void supervised_run(struct k_work *work)
{
	int64_t next = INT64_MAX;

	ARRAY_FOR_EACH_PTR(supervised, e) {
		uint8_t get[SUPERVISION_GET_HDR_LEN + LIFELINE_REPORT_MAX];
		struct supervised r = {0};
		int ret;

		k_mutex_lock(&supervised_lock, K_FOREVER);
		if (e->node != 0 && e->due <= k_uptime_get()) {
			if (e->tries == SUPERVISED_TRIES) {
				LOG_WRN("lifeline report not confirmed by %u", e->node);
				e->node = 0;
			} else {
				/* A repetition is a new session (5046 clause 4.2.8.3). */
				supervised_sid = (supervised_sid + 1) & SUPERVISION_SESSION_ID;
				e->sid = supervised_sid;
				e->tries++;
				r = *e;
			}
		}
		k_mutex_unlock(&supervised_lock);
		if (r.node == 0) {
			continue;
		}

		get[0] = ZWAVE_CC_SUPERVISION;
		get[1] = SUPERVISION_GET;
		get[2] = r.sid;
		get[3] = r.len;
		memcpy(&get[SUPERVISION_GET_HDR_LEN], r.data, r.len);
		ret = zwave_s2_send(r.node, zwave_s2_highest(), get,
				    SUPERVISION_GET_HDR_LEN + r.len);
		if (ret != 0) {
			LOG_WRN("lifeline report to %u failed: %d", r.node, ret);
		}

		k_mutex_lock(&supervised_lock, K_FOREVER);
		/* Unless it was confirmed or replaced meanwhile. */
		if (e->node == r.node && e->sid == r.sid) {
			e->due = k_uptime_get() + (SUPERVISED_WAIT_MS << (r.tries - 1));
		}
		k_mutex_unlock(&supervised_lock);
	}

	k_mutex_lock(&supervised_lock, K_FOREVER);
	ARRAY_FOR_EACH_PTR(supervised, e) {
		if (e->node != 0) {
			next = MIN(next, e->due);
		}
	}
	k_mutex_unlock(&supervised_lock);
	if (next != INT64_MAX) {
		k_work_reschedule_for_queue(&zwave_app_workq, k_work_delayable_from_work(work),
					    K_TIMEOUT_ABS_MS(next));
	}
}

static K_WORK_DELAYABLE_DEFINE(supervised_work, supervised_run);

/** Send a report until @p node confirms it, instead of an older one of the same kind. */
static void supervised_send(uint8_t node, const uint8_t *data, uint8_t len)
{
	struct supervised *slot = NULL;

	__ASSERT_NO_MSG(len <= LIFELINE_REPORT_MAX);
	k_mutex_lock(&supervised_lock, K_FOREVER);
	ARRAY_FOR_EACH_PTR(supervised, e) {
		if (e->node == node && e->data[0] == data[0] && e->data[1] == data[1]) {
			slot = e;
			break;
		}
		if (e->node == 0 && slot == NULL) {
			slot = e;
		}
	}
	if (slot != NULL) {
		*slot = (struct supervised){
			.node = node,
			.sid = SUPERVISED_UNSENT,
			.len = MIN(len, LIFELINE_REPORT_MAX),
		};
		memcpy(slot->data, data, slot->len);
	} else {
		LOG_WRN("lifeline report to %u dropped", node);
	}
	k_mutex_unlock(&supervised_lock);
	k_work_reschedule_for_queue(&zwave_app_workq, &supervised_work, K_NO_WAIT);
}

bool zwave_cc_lifeline_pending(void)
{
	bool pending = false;

	k_mutex_lock(&supervised_lock, K_FOREVER);
	ARRAY_FOR_EACH_PTR(supervised, e) {
		pending |= e->node != 0;
	}
	k_mutex_unlock(&supervised_lock);

	return pending;
}

/** A Supervision Report: whatever its status, the report of this session was delivered. */
static void supervised_confirm(const struct zwave_cc_ctx *ctx, uint8_t sid)
{
	if (ctx->group || ctx->sec == ZWAVE_SEC_NONE || ctx->sec != zwave_s2_highest()) {
		return;
	}
	k_mutex_lock(&supervised_lock, K_FOREVER);
	ARRAY_FOR_EACH_PTR(supervised, e) {
		if (e->node == ctx->src && e->sid == sid) {
			e->node = 0;
		}
	}
	k_mutex_unlock(&supervised_lock);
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
		int ret;

		/*
		 * Supervision may only go to a node that supports it, as every S2 node does
		 * (5046 clause 4.2.6.1.1).
		 * shortcut: not to End Points nor with S0, needed for a lock used that way.
		 */
		if (zwave_s2_highest() != ZWAVE_SEC_NONE && (!d[i].ep_dest || d[i].ep == 0)) {
			supervised_send(d[i].node, data, len);
			continue;
		}
		ret = zwave_assoc_send(&d[i], data, len);
		if (ret != 0) {
			LOG_WRN("lifeline report to %u failed: %d", d[i].node, ret);
		}
	}
}

int zwave_cc_send(uint8_t dst, uint8_t sec, const uint8_t *data, uint8_t len)
{
	/* What the node sends keeps a Wake Up period going too (5046 clause 8.2.8.2). */
	zwave_wake_up_heard();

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

/** Whether a command is one of an encapsulation, or prepares it. */
static bool is_encapsulation(const uint8_t *cmd, uint8_t len)
{
	return cmd[0] == ZWAVE_CC_SUPERVISION || cmd[0] == ZWAVE_CC_TRANSPORT_SERVICE ||
	       cmd[0] == ZWAVE_CC_SECURITY_0 ||
	       (cmd[0] == ZWAVE_CC_SECURITY_2 && (len < 2 || cmd[1] != ZWAVE_S2_NLS_STATE_SET));
}

/**
 * Supervision Get: run the encapsulated command once per session and report its status.
 * Supervision Report: our own report was delivered.
 */
static enum zwave_cc_status supervision_handle(const struct zwave_cc_ctx *ctx, const uint8_t *data,
					       uint8_t len)
{
	uint8_t sid, inner_len, status;
	uint8_t seen;

	if (data[1] == SUPERVISION_REPORT && len >= SUPERVISION_REPORT_MIN) {
		supervised_confirm(ctx, FIELD_GET(SUPERVISION_SESSION_ID, data[2]));
		return ZWAVE_CC_SUCCESS;
	}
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
		/* No other encapsulation goes inside, nor Supervision again (5046 4.1.3.5). */
		status =
			is_encapsulation(&data[SUPERVISION_GET_HDR_LEN], inner_len)
				? ZWAVE_CC_NO_SUPPORT
				: zwave_cc_dispatch(ctx, &data[SUPERVISION_GET_HDR_LEN], inner_len);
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
	/* Before, for a No More Information to have the last word. */
	zwave_wake_up_heard();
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
	k_mutex_lock(&supervised_lock, K_FOREVER);
	memset(supervised, 0, sizeof(supervised));
	k_mutex_unlock(&supervised_lock);
}

void zwave_app_security_changed(void)
{
	/* What legacy controllers must find first (5046 Table 2.4). */
	static const uint8_t first[] = {ZWAVE_CC_ZWAVEPLUS_INFO, ZWAVE_CC_SWITCH_BINARY,
					ZWAVE_CC_ASSOCIATION};
	bool secure = !zwave_cc_supported_at(ZWAVE_SEC_NONE);
	size_t n = 0;

	/* Z-Wave Plus Info first (5046 clause 3.2.53.1.1); once secure, and in a lock, only
	 * the always non-secure command classes (5046 clauses 2.1.4.3 and 7.2.6.8.3).
	 */
	ARRAY_FOR_EACH(first, i) {
		const struct zwave_cc *c = zwave_cc_find(first[i]);

		if (c != NULL && (!secure || c->insecure)) {
			nif_ccs[n++] = c->cc;
		}
	}
	STRUCT_SECTION_FOREACH(zwave_cc, c) {
		if (c->in_nif && memchr(first, c->cc, sizeof(first)) == NULL &&
		    (!secure || c->insecure) && n < ARRAY_SIZE(nif_ccs)) {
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
		zwave_store_fw(NULL);
		zwave_store_s2();
	} else if (event == ZWAVE_NWK_EVT_INCLUDED) {
		if (!zwave_ss_included()) {
			/* SmartStart is S2 only. */
			zwave_s0_included();
		}
		zwave_s2_included();
		zwave_wake_up_included();
	}
	if (event != ZWAVE_NWK_EVT_LEARN_TIMEOUT) {
		zwave_store_nwk();
	}
	if (app_cb->event != NULL) {
		app_cb->event(event);
	}
}

/** Answers to network commands that came S2 encrypted (Network Layer Security). */
static int secure_send(struct zwave_nwk *n, uint16_t dst, const uint8_t *data, uint8_t len)
{
	ARG_UNUSED(n);

	return zwave_s2_send(dst, zwave_s2_highest(), data, len);
}

/** A NOP or a Request Node Information, which the network layer answers. */
static void on_heard(struct zwave_nwk *n)
{
	ARG_UNUSED(n);

	zwave_wake_up_heard();
}

static const struct zwave_nwk_cb nwk_cb = {
	.rx = on_rx,
	.event = on_event,
	.secure_send = secure_send,
	.heard = on_heard,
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
#if defined(CONFIG_ZWAVE_NWK_LR)
ZWAVE_CC_DEFINE(zwave_cc_long_range, .cc = ZWAVE_CC_LONG_RANGE, .handle = protocol_handle);
#endif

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
	nif.sleeping = info->role_type == ZWAVE_PLUS_ROLE_END_NODE_SLEEPING_REPORTING;

	if (!workq_started) {
		const struct k_work_queue_config cfg = {.name = "zwave_app"};

		k_work_queue_start(&zwave_app_workq, zwave_app_stack,
				   K_THREAD_STACK_SIZEOF(zwave_app_stack),
				   CONFIG_ZWAVE_APP_THREAD_PRIORITY, &cfg);
		workq_started = true;
		/* After a restart, the first session must not look like a repeated one. */
		supervised_sid = sys_rand8_get();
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

int zwave_app_start(uint32_t home_id, uint16_t node_id)
{
	int ret = zwave_s2_start();

	if (ret != 0) {
		return ret;
	}
	zwave_app_security_changed();
	zwave_wake_up_start();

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
	zwave_store_fw(NULL);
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
	zwave_store_fw(NULL);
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
