/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Transport Service Command Class, version 2 (5046 clause 4.2.11; frames, timers and
 *	  rules of the SAR adaptation layer in ITU-T G.9959 clause 10): reassembles segmented
 *	  datagrams and segments datagrams longer than one frame.
 *
 * One datagram is received and one sent at a time. Received segments are handled in the
 * network layer's thread; timers and segment transmission run on the application work queue.
 */

#include <errno.h>
#include <string.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/util.h>

#include "app_internal.h"

LOG_MODULE_DECLARE(zwave_app, CONFIG_ZWAVE_APP_LOG_LEVEL);

/** The 5-bit command code; the low 3 bits carry data (G.9959 clause 10.1.3.1.1). */
#define CMD_MASK            GENMASK(7, 3)
/** First Segment (aSarFirstSegmentCommand, shifted into place). */
#define CMD_FIRST           0xC0
/** Segment Request. */
#define CMD_REQUEST         0xC8
/** Subsequent Segment. */
#define CMD_SUBSEQUENT      0xE0
/** Segment Complete. */
#define CMD_COMPLETE        0xE8
/** Segment Wait. */
#define CMD_WAIT            0xF0
/** Bits 10..8 of the datagram size or offset, in the low bits of a header byte. */
#define HI_BITS             GENMASK(2, 0)
/** Session ID. */
#define SESSION_ID          GENMASK(7, 4)
/** Session IDs: 4 bits. */
#define SESSION_IDS         16
/** Header extension present. */
#define EXT                 BIT(3)
/** First Segment header: Command Class, Command and size, size, Session ID. */
#define FIRST_HDR_LEN       4
/** Subsequent Segment header: as First Segment, plus the low offset byte. */
#define SUBSEQUENT_HDR_LEN  5
/** Segment FCS. */
#define FCS_LEN             2
/** Segment FCS: CRC-16-CCITT initial value (aSarFcsInitValue). */
#define FCS_INIT            0x1D0F
/** Longest segment payload sent (5046 clause 4.2.11.1). */
#define SEG_PAYLOAD_MAX     39
/** Longest datagram sent and accepted. */
#define DATAGRAM_MAX        ZWAVE_DATAGRAM_MAX
/** Longest frame sent without segmentation: a whole segment frame fits any route. */
#define UNSEGMENTED_MAX     (SUBSEQUENT_HDR_LEN + SEG_PAYLOAD_MAX + FCS_LEN)
/** Wait for missing segments (aSarTransferTimeoutR2; at least the R3 value too). */
#define RX_TIMEOUT          K_MSEC(800)
/** Wait for Segment Complete (aSarSegmentCompleteTimeoutR2; at least the R3 value too). */
#define COMPLETE_TIMEOUT    K_MSEC(1000)
/** Longer datagrams, in segments, get relaxed timing (aSarRelaxedTimingMacFrames). */
#define RELAXED_SEGMENTS    2
/** Pause between relaxed segments (aSarRelaxedTimingDelayR2; at least the R3 value too). */
#define RELAXED_DELAY       K_MSEC(35)
/** Segment Wait: pause per pending segment, in ms (G.9959 clause 10.1.3.5.3). */
#define WAIT_MS_PER_SEGMENT 100

/** Guards @ref rx and @ref tx. */
static K_MUTEX_DEFINE(ts_lock);

/** The datagram being received. */
static struct {
	uint8_t buf[DATAGRAM_MAX];
	/** Bytes received, one bit each. */
	uint8_t got[DIV_ROUND_UP(DATAGRAM_MAX, BITS_PER_BYTE)];
	uint16_t size;
	uint8_t src;
	uint8_t sid;
	/** It came by multicast or broadcast: no responses. */
	bool group;
	/** Segments are being received. */
	bool active;
	/** All received; a repeated last segment gets Segment Complete again. */
	bool done;
	/** The last segment was seen: each missing segment is requested right away. */
	bool seen_last;
	/** A Segment Request is unanswered: the next timeout discards the datagram. */
	bool requested;
} rx;

/** What the transmitter does next. */
enum tx_step {
	/** Send every segment, from the first. */
	TX_ALL,
	/** Send the segment at @ref tx offset, as requested. */
	TX_ONE,
	/** Segment Complete did not come in time. */
	TX_TIMEOUT,
};

/** The datagram being sent. */
static struct {
	uint8_t buf[DATAGRAM_MAX];
	uint8_t len;
	uint8_t dst;
	uint8_t sid;
	enum tx_step step;
	uint16_t offset;
	/** The last segment was sent again after a timeout (5046 clause 4.2.11.2.5). */
	bool retried;
	bool busy;
	/** Changes when the plan changes, so a running transmission stops. */
	uint8_t gen;
} tx;

static void rx_timeout(struct k_work *work);
static void tx_run(struct k_work *work);

/** Requests missing segments, then gives up. */
static K_WORK_DELAYABLE_DEFINE(rx_work, rx_timeout);
/** Sends segments and waits for Segment Complete. */
static K_WORK_DELAYABLE_DEFINE(tx_work, tx_run);

/** Send a short Transport Service command; failures only logged. */
static void send_cmd(uint8_t dst, const uint8_t *data, uint8_t len)
{
	int ret = zwave_nwk_send(zwave_app_nwk(), dst, data, len);

	if (ret != 0) {
		LOG_WRN("transport service command to %u failed: %d", dst, ret);
	}
}

static void send_wait(uint8_t dst, uint8_t pending)
{
	const uint8_t cmd[] = {ZWAVE_CC_TRANSPORT_SERVICE, CMD_WAIT, pending};

	send_cmd(dst, cmd, sizeof(cmd));
}

static void send_complete(uint8_t dst, uint8_t sid)
{
	const uint8_t cmd[] = {ZWAVE_CC_TRANSPORT_SERVICE, CMD_COMPLETE,
			       FIELD_PREP(SESSION_ID, sid)};

	send_cmd(dst, cmd, sizeof(cmd));
}

static void send_request(uint8_t dst, uint8_t sid, uint16_t offset)
{
	const uint8_t cmd[] = {ZWAVE_CC_TRANSPORT_SERVICE, CMD_REQUEST,
			       FIELD_PREP(SESSION_ID, sid) | FIELD_PREP(HI_BITS, offset >> 8),
			       (uint8_t)offset};

	send_cmd(dst, cmd, sizeof(cmd));
}

/** Offset of the first byte not received, or the size if all are. Lock held. */
static uint16_t first_missing(void)
{
	for (uint16_t i = 0; i < rx.size; i++) {
		if (!(rx.got[i / BITS_PER_BYTE] & BIT(i % BITS_PER_BYTE))) {
			return i;
		}
	}

	return rx.size;
}

/** Segments still missing, for Segment Wait. Lock held. */
static uint8_t pending_segments(void)
{
	uint16_t missing = 0;

	if (!rx.active) {
		return 0;
	}
	for (uint16_t i = 0; i < rx.size; i++) {
		missing += !(rx.got[i / BITS_PER_BYTE] & BIT(i % BITS_PER_BYTE));
	}

	return DIV_ROUND_UP(missing, SEG_PAYLOAD_MAX);
}

static void rx_timeout(struct k_work *work)
{
	uint8_t src, sid;
	uint16_t offset;

	ARG_UNUSED(work);

	k_mutex_lock(&ts_lock, K_FOREVER);
	if (!rx.active) {
		k_mutex_unlock(&ts_lock);
		return;
	}
	if (rx.requested || rx.group) {
		/* No answer to the request, or no requests allowed: discard (G.9959 10.1.2.5). */
		rx.active = false;
		k_mutex_unlock(&ts_lock);
		LOG_WRN("datagram from %u incomplete, discarded", rx.src);
		return;
	}
	rx.requested = true;
	src = rx.src;
	sid = rx.sid;
	offset = first_missing();
	k_work_reschedule_for_queue(&zwave_app_workq, &rx_work, RX_TIMEOUT);
	k_mutex_unlock(&ts_lock);

	send_request(src, sid, offset);
}

/**
 * @brief Give way to a node that sends us a datagram while we send it one, if its NodeID is higher
 *	  (G.9959 clause 10.1.3.6.4). Lock held.
 *
 * Aborted is only this attempt: the datagram starts again after the other one, whose segments keep
 * postponing it. With all segments sent there is nothing left to abort.
 */
static void tie_break(uint8_t src)
{
	if (tx.busy && tx.step != TX_TIMEOUT && tx.dst == src &&
	    zwave_nwk_node_id(zwave_app_nwk()) < src) {
		tx.step = TX_ALL;
		tx.gen++;
		k_work_reschedule_for_queue(&zwave_app_workq, &tx_work, RX_TIMEOUT);
	}
}

/** First or Subsequent Segment. */
static enum zwave_cc_status segment(const struct zwave_cc_ctx *ctx, const uint8_t *data,
				    uint8_t len)
{
	bool first = (data[1] & CMD_MASK) == CMD_FIRST;
	uint8_t hdr = first ? FIRST_HDR_LEN : SUBSEQUENT_HDR_LEN;
	uint16_t size, offset, missing = 0;
	uint8_t sid, plen;
	enum {
		NOTHING,
		WAIT,
		COMPLETE,
		REQUEST
	} reply = NOTHING;
	uint8_t pending = 0;
	bool deliver = false;

	if (len < hdr + FCS_LEN ||
	    crc16_itu_t(FCS_INIT, data, len - FCS_LEN) != sys_get_be16(&data[len - FCS_LEN])) {
		return ZWAVE_CC_FAIL;
	}
	size = (FIELD_GET(HI_BITS, data[1]) << 8) | data[2];
	sid = FIELD_GET(SESSION_ID, data[3]);
	offset = first ? 0 : (FIELD_GET(HI_BITS, data[3]) << 8) | data[4];
	if (data[3] & EXT) {
		/* Header extensions are skipped (G.9959 clause 10.1.3.1.4). */
		if (hdr >= len - FCS_LEN) {
			return ZWAVE_CC_FAIL;
		}
		hdr += 1 + data[hdr];
	}
	if (hdr >= len - FCS_LEN) {
		return ZWAVE_CC_FAIL;
	}
	plen = len - FCS_LEN - hdr;
	if (size > DATAGRAM_MAX || offset + plen > size) {
		return ZWAVE_CC_FAIL;
	}

	k_mutex_lock(&ts_lock, K_FOREVER);
	if (first && (!rx.active || rx.src == ctx->src)) {
		/* A new datagram, or the sender restarted this one. */
		memset(&rx, 0, sizeof(rx));
		rx.size = size;
		rx.src = ctx->src;
		rx.sid = sid;
		rx.group = ctx->group;
		rx.active = true;
	} else if (rx.src != ctx->src || rx.sid != sid || (!rx.active && !rx.done)) {
		/* Busy with another sender, or no session open (5046 clause 4.2.11.2.2). */
		pending = pending_segments();
		reply = WAIT;
		goto out;
	} else if (rx.done) {
		/* Segment Complete was lost (5046 clause 4.2.11.2.5). */
		reply = offset + plen == size ? COMPLETE : NOTHING;
		goto out;
	}
	if (size != rx.size) {
		goto out;
	}

	tie_break(ctx->src);
	memcpy(&rx.buf[offset], &data[hdr], plen);
	for (uint16_t i = offset; i < offset + plen; i++) {
		rx.got[i / BITS_PER_BYTE] |= BIT(i % BITS_PER_BYTE);
	}
	rx.requested = false;
	rx.seen_last |= offset + plen == size;
	missing = first_missing();
	if (missing == size) {
		rx.active = false;
		rx.done = true;
		k_work_cancel_delayable(&rx_work);
		reply = COMPLETE;
		deliver = true;
	} else {
		if (rx.seen_last && !rx.group) {
			rx.requested = true;
			reply = REQUEST;
		}
		k_work_reschedule_for_queue(&zwave_app_workq, &rx_work, RX_TIMEOUT);
	}
out:
	k_mutex_unlock(&ts_lock);

	if (!ctx->group) {
		switch (reply) {
		case WAIT:
			send_wait(ctx->src, pending);
			break;
		case COMPLETE:
			send_complete(ctx->src, sid);
			break;
		case REQUEST:
			send_request(ctx->src, sid, missing);
			break;
		default:
			break;
		}
	}
	if (deliver) {
		/* Only this thread writes rx.buf, so it holds until dispatch returns. */
		(void)zwave_cc_dispatch(ctx, rx.buf, size);
	}

	return ZWAVE_CC_SUCCESS;
}

/** Send one segment of the datagram in @ref tx. */
static int send_segment(uint16_t offset)
{
	uint8_t f[UNSEGMENTED_MAX];
	uint8_t plen = MIN(SEG_PAYLOAD_MAX, tx.len - offset);
	uint8_t n = 0;

	f[n++] = ZWAVE_CC_TRANSPORT_SERVICE;
	f[n++] = (offset == 0 ? CMD_FIRST : CMD_SUBSEQUENT) | FIELD_PREP(HI_BITS, tx.len >> 8);
	f[n++] = tx.len;
	f[n++] = FIELD_PREP(SESSION_ID, tx.sid) | FIELD_PREP(HI_BITS, offset >> 8);
	if (offset != 0) {
		f[n++] = (uint8_t)offset;
	}
	memcpy(&f[n], &tx.buf[offset], plen);
	n += plen;
	sys_put_be16(crc16_itu_t(FCS_INIT, f, n), &f[n]);
	n += FCS_LEN;

	return zwave_nwk_send(zwave_app_nwk(), tx.dst, f, n);
}

/** Whether the plan of generation @p gen still holds. */
static bool tx_current(uint8_t gen)
{
	bool cur;

	k_mutex_lock(&ts_lock, K_FOREVER);
	cur = tx.busy && tx.gen == gen;
	k_mutex_unlock(&ts_lock);

	return cur;
}

static void tx_run(struct k_work *work)
{
	uint8_t segments = DIV_ROUND_UP(tx.len, SEG_PAYLOAD_MAX);
	uint16_t last = (segments - 1) * SEG_PAYLOAD_MAX;
	enum tx_step step;
	uint8_t gen;
	int ret = 0;

	ARG_UNUSED(work);

	k_mutex_lock(&ts_lock, K_FOREVER);
	if (!tx.busy) {
		k_mutex_unlock(&ts_lock);
		return;
	}
	step = tx.step;
	gen = tx.gen;
	if (step == TX_TIMEOUT) {
		if (tx.retried) {
			tx.busy = false;
			k_mutex_unlock(&ts_lock);
			LOG_WRN("datagram to %u: no Segment Complete", tx.dst);
			return;
		}
		tx.retried = true;
	}
	k_mutex_unlock(&ts_lock);

	/* tx.buf, len, dst and sid only change while not busy. */
	switch (step) {
	case TX_ALL:
		for (uint16_t off = 0; off < tx.len && ret == 0; off += SEG_PAYLOAD_MAX) {
			if (off != 0 && segments > RELAXED_SEGMENTS) {
				k_sleep(RELAXED_DELAY);
			}
			if (!tx_current(gen)) {
				return;
			}
			ret = send_segment(off);
		}
		break;
	case TX_ONE:
		ret = send_segment(tx.offset);
		break;
	case TX_TIMEOUT:
		ret = send_segment(last);
		break;
	}

	k_mutex_lock(&ts_lock, K_FOREVER);
	if (tx.busy && tx.gen == gen) {
		if (ret != 0) {
			/* Repeated delivery failures abort the datagram (G.9959 10.1.2.5). */
			tx.busy = false;
			LOG_WRN("datagram to %u failed: %d", tx.dst, ret);
		} else {
			tx.step = TX_TIMEOUT;
			k_work_reschedule_for_queue(&zwave_app_workq, &tx_work, COMPLETE_TIMEOUT);
		}
	}
	k_mutex_unlock(&ts_lock);
}

/** Segment Request, Complete or Wait about the datagram being sent. */
static void tx_answer(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
{
	uint8_t cmd = data[1] & CMD_MASK;

	k_mutex_lock(&ts_lock, K_FOREVER);
	if (!tx.busy || ctx->src != tx.dst || len < 3) {
		goto out;
	}
	if (cmd == CMD_WAIT) {
		/* Pause, then restart from the first segment (G.9959 clause 10.1.3.5.3). */
		tx.step = TX_ALL;
		tx.retried = false;
		tx.gen++;
		k_work_reschedule_for_queue(&zwave_app_workq, &tx_work,
					    K_MSEC(WAIT_MS_PER_SEGMENT * data[2]));
		goto out;
	}
	if (FIELD_GET(SESSION_ID, data[2]) != tx.sid) {
		goto out;
	}
	if (cmd == CMD_COMPLETE) {
		tx.busy = false;
		k_work_cancel_delayable(&tx_work);
	} else if (len >= 4) {
		uint16_t offset = (FIELD_GET(HI_BITS, data[2]) << 8) | data[3];

		if (offset < tx.len && offset % SEG_PAYLOAD_MAX == 0) {
			tx.step = TX_ONE;
			tx.offset = offset;
			tx.gen++;
			k_work_reschedule_for_queue(&zwave_app_workq, &tx_work, K_NO_WAIT);
		}
	}
out:
	k_mutex_unlock(&ts_lock);
}

int zwave_ts_send(uint8_t dst, const uint8_t *data, uint8_t len)
{
	if (len <= UNSEGMENTED_MAX) {
		return zwave_nwk_send(zwave_app_nwk(), dst, data, len);
	}
	/* shortcut: no segmented multicast; nothing sends one yet. */
	if (len > DATAGRAM_MAX || dst == ZWAVE_NODE_ID_BROADCAST) {
		return -EMSGSIZE;
	}

	k_mutex_lock(&ts_lock, K_FOREVER);
	if (tx.busy) {
		/* One datagram at a time (G.9959 clause 10.1.3.6.1). */
		k_mutex_unlock(&ts_lock);
		return -EBUSY;
	}
	memcpy(tx.buf, data, len);
	tx.len = len;
	tx.dst = dst;
	tx.sid = (tx.sid + 1) % SESSION_IDS;
	tx.step = TX_ALL;
	tx.retried = false;
	tx.busy = true;
	tx.gen++;
	k_work_reschedule_for_queue(&zwave_app_workq, &tx_work, K_NO_WAIT);
	k_mutex_unlock(&ts_lock);

	return 0;
}

static enum zwave_cc_status handle(const struct zwave_cc_ctx *ctx, const uint8_t *data, uint8_t len)
{
	switch (data[1] & CMD_MASK) {
	case CMD_FIRST:
	case CMD_SUBSEQUENT:
		return segment(ctx, data, len);
	case CMD_REQUEST:
	case CMD_COMPLETE:
	case CMD_WAIT:
		tx_answer(ctx, data, len);
		return ZWAVE_CC_SUCCESS;
	default:
		return ZWAVE_CC_NO_SUPPORT;
	}
}

static void reset(void)
{
	k_work_cancel_delayable(&rx_work);
	k_work_cancel_delayable(&tx_work);
	k_mutex_lock(&ts_lock, K_FOREVER);
	memset(&rx, 0, sizeof(rx));
	tx.busy = false;
	tx.gen++;
	k_mutex_unlock(&ts_lock);
}

ZWAVE_CC_DEFINE(zwave_cc_transport_service, .cc = ZWAVE_CC_TRANSPORT_SERVICE, .version = 2,
		.in_nif = true, .insecure = true, .handle = handle, .reset = reset);
