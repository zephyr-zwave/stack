/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave network layer of an AL or FL end node (5006 chapter 4); a controller's builds on
 *	  it, see controller.c.
 *
 * Received frames are queued from the MAC's receive callback and handled in the network
 * layer's own thread, which may send and wait for MAC ACKs: those arrive through the radio's
 * receive callback, in another thread.
 */

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/random/random.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zephyr/zwave/nwk.h>

#include "nwk_internal.h"

LOG_MODULE_REGISTER(zwave_nwk, CONFIG_ZWAVE_NWK_LOG_LEVEL);

/** The No Operation Command Class, the whole frame (5006 clause 4.3.1). */
#define NOP_CC 0x00

/** Extended Header Type of the Destination Wake Up extension (5006 clause 4.2.2.2.1). */
#define EXT_DST_WAKE_UP     0
/** Destination Wake Up: a 1000 ms FL node. */
#define EXT_WAKE_UP_1000MS  BIT(6)
/** Destination Wake Up: a 250 ms FL node. */
#define EXT_WAKE_UP_250MS   BIT(5)
/** Extended Header Type of the Incoming Routed RSSI extension (5006 clause 4.2.2.2.2). */
#define EXT_ROUTED_RSSI     1
/** Its length: an RSSI for each repeater a route can have. */
#define EXT_ROUTED_RSSI_LEN 4
/** RSSI of a repeater that has not measured it (5006 Table 4.10). */
#define RSSI_UNAVAILABLE    0x7F

/** Routed frames alike within this time are the same one, sent again by the previous hop, in ms. */
#define ROUTED_DUPLICATE_MS 500

/**
 * What a Routed Acknowledgement or Search Result takes to be repeated once, by data rate, in ms:
 * its air time and the repeater's own time. No clause gives a value.
 */
static const uint8_t reply_hop_ms[ZWAVE_RADIO_RATE_COUNT] = {
	[ZWAVE_RADIO_RATE_R1] = 50,
	[ZWAVE_RADIO_RATE_R2] = 15,
	[ZWAVE_RADIO_RATE_R3] = 10,
};

/** Routes a controller calculates (nwkRecommendedNumberOfReturnRoutes, 5006 Table 4.73). */
#define CALCULATED_ROUTES 4
/** Return routes or calculated routes to one destination, at most. */
#define MAX_ROUTES        MAX(CONFIG_ZWAVE_NWK_RETURN_ROUTES, CALCULATED_ROUTES)
/** Those, the priority route, the last one that worked and direct range. */
#define MAX_CANDIDATES    (MAX_ROUTES + 3)

/** Offset of Hops in a routing header (5006 Table 4.5). */
#define RH_HOPS_OFFSET 1
/** Hops bits of that octet. */
#define RH_HOPS        GENMASK(3, 0)

/** Repeater Count Result in a Search Result (5006 Table 4.21). */
#define RESULT_REPEATERS GENMASK(3, 0)

/** In zwave_nwk.last_rate, a data rate plus 1: frames to the node failed at it since. */
#define RATE_FAILED BIT(7)

/** Highest MAC sequence number before wrapping to 1 (G.9959 clause 8.1.3.3.7). */
#define MAC_SEQ_MAX 0xF

/** nwkRecommendedSessionTxRandomInterval, in ms. */
#define EXPLORE_TX_RANDOM_INTERVAL 250
/** Backoff of the second repeater of an Explore Frame, at least, in ms (5006 4.2.3.1.6). */
#define EXPLORE_BACKOFF_MS         50
/** What each later repeater adds to that, in ms. */
#define EXPLORE_BACKOFF_HOP_MS     200
/** Explore Frames alike within this time are copies of one; the last hop is later by less. */
#define EXPLORE_DUPLICATE_MS       4000
/** How often a sender that waits for the answer to an Explore Frame looks if it was given up. */
#define GIVE_UP_CHECK_MS           100
/** How long learn mode tries direct range alone: nwkLearnModeMinDuration (5006 Table 4.73). */
#define LEARN_CLASSIC_TIME         K_SECONDS(2)
/** Between two network wide requests: nwkLearnModeNetworkWideMinDuration. */
#define LEARN_WIDE_GAP             K_SECONDS(4)
/** nwkSmartStartInclusionRequestDuration. */
#define SMART_START_GAP            K_SECONDS(4)
/** Half of it, when the requests of Long Range come between those of classic Z-Wave. */
#define SMART_START_LR_GAP_S       2
/** With Long Range, the least backoff: the node must hear the answer before it changes channels. */
#define SMART_START_LR_MIN_S       8
/** Backoff after the first SmartStart request, upper bound in seconds (5006 Table 4.75). */
#define SMART_START_FIRST_MAX_S    16
/** From the 8th request: 512 s, also as aNwkSmartStartMaxInclusionRequestInterval (4 * 128 s). */
#define SMART_START_MAX_S          512
/** Requests after which the backoff stops growing. */
#define SMART_START_GROWING        7

/** The steps of a SmartStart request; without Long Range only the classic ones. */
enum smart_start_step {
	/** SmartStart Prime in Long Range. */
	SMART_START_LR_PRIME,
	/** SmartStart Prime. */
	SMART_START_PRIME,
	/** SmartStart Inclusion Request in Long Range. */
	SMART_START_LR_INCLUDE,
	/** SmartStart Inclusion Request; last, as an answer over repeaters takes longest. */
	SMART_START_INCLUDE,
};

/**
 * Next MAC sequence number: 1..15, or any in channel configuration 3 (G.9959 clause 8.1.3.5) and
 * Long Range.
 */
static uint8_t next_seq(struct zwave_nwk *nwk)
{
	if (nwk->mac_seq >= MAC_SEQ_MAX && !zwave_mac_ch3(&nwk->mac) && !zwave_nwk_on_lr(nwk)) {
		nwk->mac_seq = 0;
	}
	nwk->mac_seq++;

	return nwk->mac_seq;
}

/**
 * @brief The sequence number to pass a frame on with, or to answer it with: its own, but for 0,
 *	  which channel configurations 1 and 2 do not let a sender use.
 */
static uint8_t same_seq(struct zwave_nwk *nwk, const struct zwave_mac_frame *f)
{
	return f->seq != 0 || f->ch3 ? f->seq : next_seq(nwk);
}

/**
 * @brief The channel of the frequency plan that carries @p rate.
 *
 * @param nwk The network layer.
 * @param rate Data rate.
 * @return Channel index.
 */
static uint8_t channel_for(struct zwave_nwk *nwk, enum zwave_radio_rate rate)
{
	for (uint8_t ch = 0; ch < ZWAVE_RADIO_MAX_CHANNELS; ch++) {
		const struct zwave_radio_channel *c =
			zwave_radio_region_channel(nwk->mac.region, ch);

		if (c != NULL && (c->rates & BIT(rate)) != 0) {
			return ch;
		}
	}

	return 0;
}

/** Whether @p id is one that a node may have, in classic Z-Wave or Long Range. */
static bool is_node(uint16_t id)
{
	return IN_RANGE(id, 1, ZWAVE_NODE_ID_MAX) ||
	       IN_RANGE(id, ZWAVE_NODE_ID_LR_MIN, ZWAVE_NODE_ID_LR_MAX);
}

/** Send a direct-range frame as @ref zwave_nwk_send_direct does, and tell what became of it. */
static int send_direct_info(struct zwave_nwk *nwk, uint32_t home_id, uint32_t ack_home_id,
			    uint16_t dst, const uint8_t *data, uint8_t len, bool ack,
			    enum zwave_radio_rate rate, uint16_t wake_up_ms,
			    struct zwave_mac_tx_info *info)
{
	const bool lr_broadcast = zwave_nwk_on_lr(nwk) && dst == ZWAVE_NODE_ID_BROADCAST;
	struct zwave_mac_tx tx = {
		.wake_up_ms = wake_up_ms,
		.home_id = home_id,
		.ack_home_id = ack_home_id,
		.dst = lr_broadcast ? ZWAVE_NODE_ID_LR_BROADCAST : dst,
		.seq = next_seq(nwk),
		.ack_req =
			ack && dst != ZWAVE_NODE_ID_BROADCAST && dst != ZWAVE_NODE_ID_LR_BROADCAST,
		/* Slower than the node is known to support (G.9959 clause 8.1.3.3.4). */
		.speed_modified =
			dst <= ZWAVE_NODE_ID_MAX && rate + 1 < (nwk->last_rate[dst] & ~RATE_FAILED),
		.channel = channel_for(nwk, rate),
		.rate = rate,
		.payload = data,
		.payload_len = len,
		.info = info,
	};
	int ret = zwave_mac_send(&nwk->mac, &tx);

	if (lr_broadcast) {
		/* The controller listens on one of the channels, not known before it is heard. */
		tx.lr_other_channel = true;
		ret = zwave_mac_send(&nwk->mac, &tx) == 0 ? 0 : ret;
	}

	return ret;
}

int zwave_nwk_send_direct(struct zwave_nwk *nwk, uint32_t home_id, uint32_t ack_home_id,
			  uint16_t dst, const uint8_t *data, uint8_t len, bool ack,
			  enum zwave_radio_rate rate, uint16_t wake_up_ms)
{
	return send_direct_info(nwk, home_id, ack_home_id, dst, data, len, ack, rate, wake_up_ms,
				NULL);
}

/** Send a direct-range frame on this node's HomeID; see @ref zwave_nwk_send_direct. */
static int send_direct(struct zwave_nwk *nwk, uint16_t dst, const uint8_t *data, uint8_t len,
		       bool ack, enum zwave_radio_rate rate)
{
	return zwave_nwk_send_direct(nwk, 0, 0, dst, data, len, ack, rate, 0);
}

/**
 * @brief Data rate to use towards @p node: the last one it was heard at, unless that failed.
 *
 * @param nwk The network layer.
 * @param node NodeID.
 * @return Data rate.
 */
static enum zwave_radio_rate rate_to(struct zwave_nwk *nwk, uint16_t node)
{
	if (zwave_nwk_on_lr(nwk) || node >= ZWAVE_NODE_ID_LR_MIN) {
		return ZWAVE_RADIO_RATE_LR1;
	}
	if (node <= ZWAVE_NODE_ID_MAX && nwk->last_rate[node] != 0 &&
	    (nwk->last_rate[node] & RATE_FAILED) == 0) {
		return nwk->last_rate[node] - 1;
	}

	return zwave_nwk_default_rate(nwk);
}

int zwave_nwk_send_test(struct zwave_nwk *nwk, uint16_t dst, uint8_t damping_db, bool slow)
{
	static const uint8_t nop[] = {NOP_CC};
	const enum zwave_radio_rate known = rate_to(nwk, dst);
	/* The plans with three channels have R3 alone, and Long Range has one data rate. */
	const bool slower = slow && known != ZWAVE_RADIO_RATE_LR1 &&
			    zwave_nwk_default_rate(nwk) != ZWAVE_RADIO_RATE_R3;
	const enum zwave_radio_rate rate = slower ? ZWAVE_RADIO_RATE_R1 : known;
	const struct zwave_mac_tx tx = {
		.dst = dst,
		.seq = next_seq(nwk),
		.ack_req = true,
		.damping_db = damping_db,
		.channel = channel_for(nwk, rate),
		.rate = rate,
		.payload = nop,
		.payload_len = sizeof(nop),
	};

	if (!is_node(dst)) {
		return -EINVAL;
	}

	return zwave_mac_send(&nwk->mac, &tx);
}

int zwave_nwk_reply(struct zwave_nwk *nwk, uint16_t dst, const uint8_t *data, uint8_t len)
{
	if (nwk->rx_secure && nwk->cb->secure_send != NULL) {
		return nwk->cb->secure_send(nwk, dst, data, len);
	}

	return zwave_nwk_send(nwk, dst, data, len);
}

/**
 * @brief Whether NLS covers a network command once the node is S2 bootstrapped (5046 Tables
 *	  4.21 and 4.22); the others are never or not covered (Tables 4.23 and 4.24).
 */
bool zwave_nwk_nls_covered(uint8_t cmd)
{
	switch (cmd) {
	case ZWAVE_CMD_NODE_INFO:
	case ZWAVE_CMD_REQUEST_NODE_INFO:
	case ZWAVE_CMD_ASSIGN_ID:
	case ZWAVE_CMD_TRANSFER_PRESENTATION:
	case ZWAVE_CMD_LOST:
	case ZWAVE_CMD_ACCEPT_LOST:
	case ZWAVE_CMD_NOP_POWER:
	case ZWAVE_CMD_SET_NWI_MODE:
	case ZWAVE_CMD_EXCLUDE_REQUEST:
	case ZWAVE_CMD_INCLUDED_NODE_INFO:
	case ZWAVE_CMD_SMART_START_PRIME:
	case ZWAVE_CMD_SMART_START_INCLUDE:
		return false;
	default:
		return true;
	}
}

int zwave_nwk_send_no_home(struct zwave_nwk *nwk, const uint8_t *data, uint8_t len,
			   enum zwave_radio_rate rate)
{
	const struct zwave_mac_tx tx = {
		.no_home = true,
		.dst = ZWAVE_NODE_ID_UNINIT,
		.seq = next_seq(nwk),
		.ack_req = true,
		.channel = channel_for(nwk, rate),
		.rate = rate,
		.payload = data,
		.payload_len = len,
	};

	return zwave_mac_send(&nwk->mac, &tx);
}

int zwave_nwk_send_nif(struct zwave_nwk *nwk, uint8_t dst, enum zwave_radio_rate rate)
{
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	int len = zwave_nwk_nif_encode(nwk->info, zwave_mac_ch3(&nwk->mac), buf, sizeof(buf));

	if (len < 0) {
		return len;
	}

	return send_direct(nwk, dst, buf, len, false, rate);
}

int zwave_nwk_send_node_info(struct zwave_nwk *nwk, uint16_t dst)
{
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	int len;

	if (rate_to(nwk, dst) == ZWAVE_RADIO_RATE_LR1) {
		len = zwave_nwk_lr_nif_encode(nwk->info, ZWAVE_LR_CMD_NODE_INFO, buf, sizeof(buf));
		return len < 0 ? len : send_direct(nwk, dst, buf, len, false, ZWAVE_RADIO_RATE_LR1);
	}

	return zwave_nwk_send_nif(nwk, dst, rate_to(nwk, dst));
}

void zwave_nwk_lock_last_routes(struct zwave_nwk *nwk, bool locked)
{
	nwk->last_route_locked = locked;
}

void zwave_nwk_set_max_calculated(struct zwave_nwk *nwk, uint8_t max)
{
	nwk->max_calculated = max;
}

/**
 * @brief Send a DLPDU in a new Explore Frame (5006 clause 4.2.3).
 *
 * @param nwk The network layer.
 * @param cmd Normal or Inclusion Request.
 * @param home_id HomeID of the MPDU, or 0 for the node's.
 * @param dst Destination NodeID.
 * @param ack Whether to set Ack Request; nothing waits for the ACK.
 * @param seq MAC sequence number.
 * @param dl The DLPDU.
 * @param len Its length.
 */
static int send_explore(struct zwave_nwk *nwk, enum zwave_nwk_explore_cmd cmd, uint32_t home_id,
			uint8_t dst, bool ack, uint8_t seq, const uint8_t *dl, uint8_t len)
{
	/* No repeater yet; each one adds itself (5006 clause 4.2.3.1.4). */
	const struct zwave_nwk_ehdr h = {
		.cmd = cmd,
		.interval_ms = EXPLORE_TX_RANDOM_INTERVAL,
		.ttl = ZWAVE_NWK_EXPLORE_TTL,
	};
	/* The Network HomeID is 0 from the sender (5006 clause 4.2.3.3.2). */
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE] = {0};
	const uint8_t off = ZWAVE_NWK_EHDR_LEN +
			    (cmd == ZWAVE_NWK_EXPLORE_INCLUSION ? ZWAVE_NWK_EHDR_HOME_LEN : 0);

	if (len > sizeof(buf) - off) {
		return -ENOMEM;
	}
	zwave_nwk_ehdr_encode(&h, buf);
	memcpy(&buf[off], dl, len);

	const struct zwave_mac_tx tx = {
		.dst = dst,
		.ack_req = ack,
		.seq = seq,
		.explore = true,
		.home_id = home_id,
		.channel = channel_for(nwk, zwave_nwk_default_rate(nwk)),
		.rate = zwave_nwk_default_rate(nwk),
		.payload = buf,
		.payload_len = off + len,
	};

	return zwave_mac_send(&nwk->mac, &tx);
}

int zwave_nwk_send_nwi_mode(struct zwave_nwk *nwk, uint8_t minutes)
{
	const uint8_t cmd[NWI_LEN] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_SET_NWI_MODE,
				      minutes != 0 ? NWI_MODE_ON : NWI_MODE_OFF, minutes};

	return send_explore(nwk, ZWAVE_NWK_EXPLORE_NORMAL, 0, ZWAVE_NODE_ID_BROADCAST, false,
			    next_seq(nwk), cmd, sizeof(cmd));
}

/** Broadcast a DLPDU in an Inclusion Request Explore Frame; see @ref send_explore. */
static int send_inclusion_request(struct zwave_nwk *nwk, uint32_t home_id, bool ack,
				  const uint8_t *dl, uint8_t len)
{
	return send_explore(nwk, ZWAVE_NWK_EXPLORE_INCLUSION, home_id, ZWAVE_NODE_ID_BROADCAST, ack,
			    next_seq(nwk), dl, len);
}

/** SmartStart Prime or Inclusion Request: the NIF fields with another command. */
static int send_smart_start(struct zwave_nwk *nwk, uint8_t cmd)
{
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	int len = zwave_nwk_nif_encode(nwk->info, zwave_mac_ch3(&nwk->mac), buf, sizeof(buf));

	if (len < 0) {
		return len;
	}
	buf[DL_CMD] = cmd;

	return send_inclusion_request(nwk, nwk->nwi_home_id, false, buf, len);
}

/** Seconds before SmartStart request @p n + 1, at least @p min for the first (5006 Table 4.75). */
static uint32_t smart_start_backoff(uint8_t n, uint8_t min)
{
	uint32_t lo;

	if (n <= 1) {
		return min + sys_rand32_get() % (SMART_START_FIRST_MAX_S + 1 - min);
	}
	if (n >= SMART_START_GROWING) {
		return SMART_START_MAX_S;
	}
	/* Request 3 waits 16..32 s, each later one twice as long. */
	lo = SMART_START_FIRST_MAX_S << (n - 2);

	return lo + sys_rand32_get() % (lo + 1);
}

/**
 * @brief SmartStart timer: Prime, then the Inclusion Request 4 s later, then back off.
 *
 * With Long Range, its Prime and Inclusion Request go 2 s before the classic ones, so that both
 * networks get requests as far apart as Table 4.75 says, and time to answer.
 */
static void smart_start_fn(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct zwave_nwk *nwk = CONTAINER_OF(dwork, struct zwave_nwk, smart_start_work);
	const bool lr_too = IS_ENABLED(CONFIG_ZWAVE_NWK_LR) && zwave_nwk_lr_able(nwk);
	const uint8_t first = lr_too ? SMART_START_LR_PRIME : SMART_START_PRIME;
	k_timeout_t wait = lr_too ? K_SECONDS(SMART_START_LR_GAP_S) : SMART_START_GAP;
	uint8_t step = nwk->smart_start_step;
	int ret;

	if (!nwk->smart_start) {
		return;
	}
	if (step == SMART_START_LR_PRIME && !lr_too) {
		step = SMART_START_PRIME;
	}
	if (lr_too) {
		zwave_nwk_use_lr(nwk,
				 step == SMART_START_LR_PRIME || step == SMART_START_LR_INCLUDE);
	}
	if (zwave_nwk_on_lr(nwk)) {
		ret = zwave_nwk_lr_smart_start(nwk, step == SMART_START_LR_INCLUDE);
	} else {
		ret = send_smart_start(nwk, step == SMART_START_INCLUDE
						    ? ZWAVE_CMD_SMART_START_INCLUDE
						    : ZWAVE_CMD_SMART_START_PRIME);
	}
	if (step == SMART_START_INCLUDE) {
		if (nwk->smart_start_requests < UINT8_MAX) {
			nwk->smart_start_requests++;
		}
		/* From the last Inclusion Request to the next Prime, in each network. */
		wait = lr_too ? K_SECONDS(smart_start_backoff(nwk->smart_start_requests,
							      SMART_START_LR_MIN_S) -
					  SMART_START_LR_GAP_S)
			      : K_SECONDS(smart_start_backoff(nwk->smart_start_requests, 0));
		nwk->smart_start_step = first;
	} else {
		nwk->smart_start_step = step + (lr_too ? 1 : 2);
	}
	k_work_reschedule_for_queue(&nwk->workq, dwork, wait);
	if (ret != 0) {
		LOG_WRN("SmartStart request failed: %d", ret);
	}
}

/**
 * @brief Let an FL node sleep if nothing needs it awake; call after any of that changed.
 *
 * A node that sleeps with its radio off also does so in no network and between SmartStart
 * requests. shortcut: an FL node never sleeps in no network; do so if one must wait for its
 * inclusion on battery.
 */
static void update_sleep(struct zwave_nwk *nwk)
{
	/* S2 also calls this while the application resets, before zwave_nwk_init(). */
	const bool idle = nwk->info != NULL && nwk->info->sleeping
				  ? !nwk->learning || (nwk->smart_start && !nwk->learn_included)
				  : nwk->node_id != ZWAVE_NODE_ID_UNINIT && !nwk->learning;

	zwave_mac_allow_sleep(&nwk->mac, idle && !nwk->keep_awake);
}

void zwave_nwk_update_promiscuous(struct zwave_nwk *nwk)
{
	const bool ctl = IS_ENABLED(CONFIG_ZWAVE_NWK_CONTROLLER) && nwk->ctl != NULL &&
			 zwave_ctl_hears_all(nwk->ctl);

	zwave_mac_set_promiscuous(&nwk->mac,
				  (nwk->learning && !nwk->smart_start) || nwk->nwi || ctl);
}

/**
 * @brief Leave learn mode and report @p event, if any.
 *
 * A node that took Assign IDs is in the network, also when the rest of the inclusion never came:
 * it reports that, whatever ended learn mode.
 */
void zwave_nwk_learn_end(struct zwave_nwk *nwk, int event)
{
	if (nwk->learn_included) {
		nwk->learn_included = false;
		event = ZWAVE_NWK_EVT_INCLUDED;
	}
	nwk->learning = false;
	nwk->learn_update = false;
	zwave_nwk_update_promiscuous(nwk);
	zwave_mac_set_ack_any_home(&nwk->mac, false);
	k_work_cancel_delayable(&nwk->learn_timeout);
	k_work_cancel_delayable(&nwk->learn_wide_work);
	if (IS_ENABLED(CONFIG_ZWAVE_NWK_CONTROLLER) && nwk->ctl != NULL && event >= 0) {
		/* The controller has its own events. */
		zwave_ctl_learned(nwk->ctl, event);
	} else if (event >= 0 && nwk->cb->event != NULL) {
		nwk->cb->event(nwk, event);
	}
	update_sleep(nwk);
}

/** Learn mode timer expired. */
static void learn_timeout_fn(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct zwave_nwk *nwk = CONTAINER_OF(dwork, struct zwave_nwk, learn_timeout);

	if (nwk->learning && nwk->learn_included && zwave_nwk_on_lr(nwk)) {
		/* Not included before the last step (5006 clause 6.5.4.1.4): ask again. */
		LOG_WRN("Long Range inclusion stopped halfway");
		zwave_nwk_leave(nwk);
		(void)zwave_nwk_smart_start(nwk, nwk->nwi_home_id, nwk->auth_home_id);
	} else if (nwk->learning) {
		zwave_nwk_learn_end(nwk, ZWAVE_NWK_EVT_LEARN_TIMEOUT);
	}
}

/**
 * @brief Ask through the repeaters: a joining node with its Node Information Frame (5006 clause
 *	  4.5.4.2), a leaving one with an Exclude Request (5006 clause 4.5.5.3). Long Range has
 *	  no repeaters: there it asks again.
 */
static void learn_wide_fn(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct zwave_nwk *nwk = CONTAINER_OF(dwork, struct zwave_nwk, learn_wide_work);
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	int len = zwave_nwk_nif_encode(nwk->info, zwave_mac_ch3(&nwk->mac), buf, sizeof(buf));
	int ret = len;

	if (!nwk->learning || nwk->learn_included || nwk->learn_update) {
		return;
	}
	if (zwave_nwk_on_lr(nwk)) {
		ret = zwave_nwk_lr_exclude_request(nwk);
	} else if (len >= 0 && nwk->node_id == ZWAVE_NODE_ID_UNINIT) {
		ret = send_inclusion_request(nwk, 0, true, buf, len);
	} else if (len >= 0) {
		buf[DL_CMD] = ZWAVE_CMD_EXCLUDE_REQUEST;
		ret = send_explore(nwk, ZWAVE_NWK_EXPLORE_NORMAL, 0, ZWAVE_NODE_ID_BROADCAST, false,
				   next_seq(nwk), buf, len);
	}
	if (ret < 0) {
		LOG_WRN("network wide request failed: %d", ret);
	}
	k_work_reschedule_for_queue(&nwk->workq, dwork, LEARN_WIDE_GAP);
}

/** Enable NWI mode for @p minutes, or disable it with 0 (5006 clause 4.3.2.29). */
static void set_nwi(struct zwave_nwk *nwk, uint8_t minutes)
{
	nwk->nwi = minutes != 0;
	if (nwk->nwi) {
		k_work_reschedule_for_queue(&nwk->workq, &nwk->nwi_timeout, K_MINUTES(minutes));
	} else {
		k_work_cancel_delayable(&nwk->nwi_timeout);
	}
	zwave_nwk_update_promiscuous(nwk);
}

/** NWI mode timer expired. */
static void nwi_timeout_fn(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);

	set_nwi(CONTAINER_OF(dwork, struct zwave_nwk, nwi_timeout), 0);
}

/** Start the learn mode timer, or start it again. */
static void restart_learn_timeout(struct zwave_nwk *nwk)
{
	k_work_reschedule_for_queue(&nwk->workq, &nwk->learn_timeout,
				    K_MSEC(CONFIG_ZWAVE_NWK_LEARN_TIMEOUT_MS));
}

void zwave_nwk_set_address(struct zwave_nwk *nwk, uint32_t home_id, uint16_t node_id)
{
	if (IS_ENABLED(CONFIG_ZWAVE_NWK_LR)) {
		zwave_nwk_use_lr(nwk, node_id >= ZWAVE_NODE_ID_LR_MIN);
	}
	k_mutex_lock(&nwk->lock, K_FOREVER);
	nwk->home_id = home_id;
	nwk->node_id = node_id;
	memset(nwk->last_route_dst, ZWAVE_NODE_ID_UNINIT, sizeof(nwk->last_route_dst));
	(void)zwave_mac_set_address(&nwk->mac, home_id, node_id);
	k_mutex_unlock(&nwk->lock);
	update_sleep(nwk);
}

uint32_t zwave_nwk_random_home_id(void)
{
	return RANDOM_HOME_ID_BASE | sys_rand32_get();
}

void zwave_nwk_leave(struct zwave_nwk *nwk)
{
	nwk->learn_included = false;
	memset(nwk->last_rate, 0, sizeof(nwk->last_rate));
	set_nwi(nwk, 0);
	zwave_nwk_set_address(nwk, zwave_nwk_random_home_id(), ZWAVE_NODE_ID_UNINIT);
	k_mutex_lock(&nwk->lock, K_FOREVER);
	memset(nwk->route_dst, ZWAVE_NODE_ID_UNINIT, sizeof(nwk->route_dst));
	memset(nwk->routes, 0, sizeof(nwk->routes));
	memset(nwk->range_mask, 0, sizeof(nwk->range_mask));
	k_mutex_unlock(&nwk->lock);
}

void zwave_nwk_send_complete(struct zwave_nwk *nwk, uint8_t dst)
{
	uint8_t complete[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_COMMAND_COMPLETE, 0};

	/* Sequence numbers 1..255, 0 meaning unused (5006 clause 4.3.2.7.1). */
	nwk->complete_seq = nwk->complete_seq == UINT8_MAX ? 1 : nwk->complete_seq + 1;
	complete[DL_PARAM] = nwk->complete_seq;
	(void)zwave_nwk_reply(nwk, dst, complete, sizeof(complete));
}

/**
 * @brief Find Nodes in Range: probe each node with NOP Power, after a beam if the Wake Up Time
 *	  asks for one, then report completion
 *	  (5006 clause 4.3.2.4.3 and Figure 4.45).
 */
static void find_nodes_in_range(struct zwave_nwk *nwk, uint8_t src, const uint8_t *p, uint8_t len)
{
	/* NOP Power with Tx Power Register 0 and no dampening (5006 Table 4.59). */
	static const uint8_t nop_power[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_NOP_POWER, 0x00, 0x00};
	enum zwave_radio_rate rate =
		zwave_mac_ch3(&nwk->mac) ? ZWAVE_RADIO_RATE_R3 : ZWAVE_RADIO_RATE_R1;
	uint16_t wake_up_ms = 0;
	bool speed_present;
	uint8_t mask_len;
	uint8_t speed_byte;
	uint8_t asked = 0;
	int opt_len;

	if (len < DL_PARAM + 1) {
		return;
	}
	speed_present = (p[DL_PARAM] & FIND_SPEED_PRESENT) != 0;
	mask_len = FIELD_GET(FIND_MASK_LEN, p[DL_PARAM]);
	opt_len = len - (DL_PARAM + 1 + mask_len);
	if (opt_len < 0 || opt_len > FIND_OPT_LEN || (speed_present && opt_len != FIND_OPT_LEN)) {
		/* The Bitmask Length does not match the frame. */
		return;
	}
	for (int i = 0; i < mask_len; i++) {
		asked |= p[DL_PARAM + 1 + i];
	}
	if (asked == 0) {
		/* Asks for no node (5006 clause 4.3.2.4). */
		return;
	}
	/* Wake Up Time, then the Data rate, follow the mask when present. */
	speed_byte = DL_PARAM + 1 + mask_len + 1;
	if (len >= speed_byte) {
		if (p[speed_byte - 1] == WAKE_UP_1000MS) {
			wake_up_ms = ZWAVE_MAC_FL_1000MS;
		} else if (p[speed_byte - 1] == WAKE_UP_250MS) {
			wake_up_ms = ZWAVE_MAC_FL_250MS;
		}
	}
	/* Also without Speed Present, which Silicon Labs' nodes do not look at. */
	if (len > speed_byte) {
		uint8_t code = FIELD_GET(FIND_DATA_RATE, p[speed_byte]);

		/* 5006 Table 4.34: 1 = 9.6, 2 = 40, 3 = 100 kbit/s, above that reserved. */
		if (code > ZWAVE_RADIO_RATE_R3 + 1) {
			return;
		}
		if (code >= 1) {
			rate = code - 1;
		}
	}

	memset(nwk->range_mask, 0, sizeof(nwk->range_mask));
	for (int id = 1; id <= MIN(mask_len * BITS_PER_BYTE, ZWAVE_NODE_ID_MAX); id++) {
		int bit = id - 1;

		if (id == nwk->node_id ||
		    (p[DL_PARAM + 1 + bit / BITS_PER_BYTE] & BIT(bit % BITS_PER_BYTE)) == 0) {
			continue;
		}
		if (zwave_nwk_send_direct(nwk, 0, 0, id, nop_power, sizeof(nop_power), true, rate,
					  wake_up_ms) == 0) {
			nwk->range_mask[bit / BITS_PER_BYTE] |= BIT(bit % BITS_PER_BYTE);
		}
	}

	zwave_nwk_send_complete(nwk, src);
}

/** Get Nodes in Range: return Range Info with the last range test (5006 clause 4.3.2.5). */
static void get_nodes_in_range(struct zwave_nwk *nwk, uint8_t src, const uint8_t *p, uint8_t len)
{
	uint8_t info[DL_PARAM + 1 + ZWAVE_NWK_NODE_MASK_SIZE + 1] = {
		ZWAVE_CC_PROTOCOL,
		ZWAVE_CMD_NODE_RANGE_INFO,
		ZWAVE_NWK_NODE_MASK_SIZE,
	};

	memcpy(&info[DL_PARAM + 1], nwk->range_mask, ZWAVE_NWK_NODE_MASK_SIZE);
	info[sizeof(info) - 1] = len > DL_PARAM ? p[DL_PARAM] : WAKE_UP_NONE;
	(void)zwave_nwk_reply(nwk, src, info, sizeof(info));

	/* A joining node ends learn mode when it returns Range Info (5006 clause 4.5.4.1). */
	if (nwk->learning && nwk->learn_included) {
		zwave_nwk_learn_end(nwk, ZWAVE_NWK_EVT_INCLUDED);
	}
}

uint8_t zwave_nwk_suc_id(struct zwave_nwk *nwk)
{
	uint8_t suc = ZWAVE_NODE_ID_UNINIT;

	k_mutex_lock(&nwk->lock, K_FOREVER);
	for (int i = 0; i < CONFIG_ZWAVE_NWK_RETURN_ROUTE_DESTS; i++) {
		for (int r = 0; r < CONFIG_ZWAVE_NWK_RETURN_ROUTES; r++) {
			if ((nwk->routes[i][r].flags & ZWAVE_NWK_ROUTE_SUC) != 0) {
				suc = nwk->route_dst[i];
			}
		}
	}
	k_mutex_unlock(&nwk->lock);

	return suc;
}

/** Forget any other SUC: a network has one, and the latest assignment names it. */
static void forget_other_sucs(struct zwave_nwk *nwk, uint8_t suc)
{
	for (int i = 0; i < CONFIG_ZWAVE_NWK_RETURN_ROUTE_DESTS; i++) {
		for (int r = 0; r < CONFIG_ZWAVE_NWK_RETURN_ROUTES && nwk->route_dst[i] != suc;
		     r++) {
			nwk->routes[i][r].flags &= ~ZWAVE_NWK_ROUTE_SUC;
		}
	}
}

/** Forget return route @p number to the SUC. */
static void erase_suc_route(struct zwave_nwk *nwk, uint8_t number)
{
	k_mutex_lock(&nwk->lock, K_FOREVER);
	for (int i = 0; i < CONFIG_ZWAVE_NWK_RETURN_ROUTE_DESTS; i++) {
		if ((nwk->routes[i][number].flags & ZWAVE_NWK_ROUTE_SUC) != 0) {
			memset(&nwk->routes[i][number], 0, sizeof(nwk->routes[i][number]));
		}
	}
	k_mutex_unlock(&nwk->lock);
}

/**
 * @brief Store an Assign (SUC) Return Route (5006 clauses 4.3.2.12.3 and 4.3.2.20.3).
 *
 * It may have no more Repeater fields than the route has repeaters (5012 clauses 3.43.2 and
 * 3.44.2), and one for the SUC with NodeID 0 erases the route (5012 clause 3.37.3).
 */
static void assign_return_route(struct zwave_nwk *nwk, const uint8_t *p, uint8_t len)
{
	uint8_t dst;
	uint8_t number;
	uint8_t hops;
	uint8_t suc;
	uint8_t info;
	int slot = -1;

	if (len < ARR_REPEATERS) {
		return;
	}
	dst = p[ARR_DST];
	number = FIELD_GET(ARR_ROUTE_NUMBER, p[ARR_ROUTE]);
	hops = FIELD_GET(ARR_HOPS, p[ARR_ROUTE]);
	if (number >= CONFIG_ZWAVE_NWK_RETURN_ROUTES || hops > ZWAVE_NWK_MAX_REPEATERS ||
	    len < ARR_REPEATERS + hops || dst > ZWAVE_NODE_ID_MAX) {
		return;
	}
	if (dst == ZWAVE_NODE_ID_UNINIT) {
		if (p[DL_CMD] == ZWAVE_CMD_ASSIGN_SUC_RETURN_ROUTE) {
			erase_suc_route(nwk, number);
			goto changed;
		}
		return;
	}
	info = len > ARR_REPEATERS + hops ? p[MIN(len - 1, ARR_DST_INFO)] : 0;

	k_mutex_lock(&nwk->lock, K_FOREVER);
	if (p[DL_CMD] == ZWAVE_CMD_ASSIGN_SUC_RETURN_ROUTE) {
		forget_other_sucs(nwk, dst);
		suc = dst;
	} else {
		suc = zwave_nwk_suc_id(nwk);
	}
	for (int i = 0; i < CONFIG_ZWAVE_NWK_RETURN_ROUTE_DESTS && slot < 0; i++) {
		if (nwk->route_dst[i] == dst) {
			slot = i;
		}
	}
	for (int i = 0; i < CONFIG_ZWAVE_NWK_RETURN_ROUTE_DESTS && slot < 0; i++) {
		if (nwk->route_dst[i] == ZWAVE_NODE_ID_UNINIT) {
			slot = i;
		}
	}
	/*
	 * shortcut: a full table drops its first destination but the SUC, which is known by its
	 * routes only; size it with Kconfig.
	 */
	if (slot < 0) {
		slot = nwk->route_dst[0] == suc ? 1 : 0;
	}
	if (nwk->route_dst[slot] != dst || number == 0) {
		/* Route 0 starts a new set of routes (5006 clause 4.3.2.12.1). */
		memset(nwk->routes[slot], 0, sizeof(nwk->routes[slot]));
	}
	nwk->route_dst[slot] = dst;
	nwk->routes[slot][number].hops = hops;
	nwk->routes[slot][number].flags |= ZWAVE_NWK_ROUTE_DEFINED;
	if (dst == suc) {
		nwk->routes[slot][number].flags |= ZWAVE_NWK_ROUTE_SUC;
	}
	switch (FIELD_GET(ARR_DST_WAKE_UP, info)) {
	case ARR_WAKE_UP_250MS:
		nwk->routes[slot][number].wake_up_ms = ZWAVE_MAC_FL_250MS;
		break;
	case ARR_WAKE_UP_1000MS:
		nwk->routes[slot][number].wake_up_ms = ZWAVE_MAC_FL_1000MS;
		break;
	default:
		nwk->routes[slot][number].wake_up_ms = 0;
		break;
	}
	memset(nwk->routes[slot][number].repeaters, 0, ZWAVE_NWK_MAX_REPEATERS);
	memcpy(nwk->routes[slot][number].repeaters, &p[ARR_REPEATERS], hops);
	k_mutex_unlock(&nwk->lock);

changed:
	if (nwk->cb->event != NULL) {
		nwk->cb->event(nwk, ZWAVE_NWK_EVT_ROUTES_CHANGED);
	}
}

/** Handle an Assign (SUC) Return Route Priority (5006 clauses 4.3.2.31.3 and 4.3.2.32.3). */
static void assign_priority_route(struct zwave_nwk *nwk, const uint8_t *p, uint8_t len)
{
	bool changed = false;

	if (len < ARP_LEN || p[ARR_DST] == ZWAVE_NODE_ID_UNINIT ||
	    p[ARP_ROUTE] >= CONFIG_ZWAVE_NWK_RETURN_ROUTES) {
		return;
	}
	k_mutex_lock(&nwk->lock, K_FOREVER);
	for (int i = 0; i < CONFIG_ZWAVE_NWK_RETURN_ROUTE_DESTS; i++) {
		struct zwave_nwk_route *routes = nwk->routes[i];

		if (nwk->route_dst[i] != p[ARR_DST] ||
		    (routes[p[ARP_ROUTE]].flags & ZWAVE_NWK_ROUTE_DEFINED) == 0) {
			continue;
		}
		for (int r = 0; r < CONFIG_ZWAVE_NWK_RETURN_ROUTES; r++) {
			WRITE_BIT(routes[r].flags, LOG2(ZWAVE_NWK_ROUTE_PRIORITY),
				  r == p[ARP_ROUTE]);
		}
		if (p[DL_CMD] == ZWAVE_CMD_ASSIGN_SUC_RETURN_ROUTE_PRIORITY) {
			forget_other_sucs(nwk, p[ARR_DST]);
			routes[p[ARP_ROUTE]].flags |= ZWAVE_NWK_ROUTE_SUC;
		}
		changed = true;
	}
	k_mutex_unlock(&nwk->lock);

	if (changed && nwk->cb->event != NULL) {
		nwk->cb->event(nwk, ZWAVE_NWK_EVT_ROUTES_CHANGED);
	}
}

/** Pass a lost node's call for help on to the SUC (5006 clause 4.3.2.22.3). */
static void forward_lost(struct zwave_nwk *nwk, uint8_t src, const uint8_t *p, uint8_t len)
{
	uint8_t suc = zwave_nwk_suc_id(nwk);

	if (suc != ZWAVE_NODE_ID_UNINIT && suc != src) {
		(void)zwave_nwk_send(nwk, suc, p, len);
	}
}

/**
 * @brief Handle a DLPDU addressed to this node or broadcast.
 *
 * @param nwk The network layer.
 * @param f The MPDU it came in; for the sender and the addressing.
 * @param p The DLPDU.
 * @param len Its length.
 */
static void handle_dlpdu(struct zwave_nwk *nwk, const struct zwave_mac_frame *f, const uint8_t *p,
			 uint8_t len)
{
	bool group = f->header_type == ZWAVE_MAC_HDR_MULTICAST ||
		     f->dst == ZWAVE_NODE_ID_BROADCAST || f->dst == ZWAVE_NODE_ID_LR_BROADCAST;

	if (f->rate == ZWAVE_RADIO_RATE_LR1 && (len == 0 || p[DL_CC] < ZWAVE_CC_FIRST_APP)) {
		if (IS_ENABLED(CONFIG_ZWAVE_NWK_CONTROLLER) && nwk->ctl != NULL) {
			zwave_ctl_lr_rx(nwk->ctl, f, p, len);
		} else {
			zwave_nwk_lr_rx(nwk, f, p, len);
		}
		return;
	}
	if (len == 0 || p[DL_CC] == ZWAVE_CC_NO_OPERATION) {
		zwave_nwk_heard(nwk);
		return;
	}
	if (p[DL_CC] >= ZWAVE_CC_FIRST_APP) {
		const struct zwave_nwk_rx rx = {
			.src = f->src,
			.group = group,
			.multicast = f->header_type == ZWAVE_MAC_HDR_MULTICAST,
			.explore = f->header_type == ZWAVE_MAC_HDR_EXPLORE,
			.low_power = f->low_power,
			.data = p,
			.len = len,
			.rssi_dbm = f->rssi_dbm,
		};

		if (f->home_id == nwk->home_id && nwk->cb->rx != NULL) {
			nwk->cb->rx(nwk, &rx);
		}
		return;
	}
	if (p[DL_CC] != ZWAVE_CC_PROTOCOL || len < DL_PARAM) {
		return;
	}
	if ((nwk->nls || (IS_ENABLED(CONFIG_ZWAVE_NWK_CONTROLLER) && nwk->ctl != NULL &&
			  zwave_ctl_nls(nwk->ctl, f->src))) &&
	    !nwk->rx_secure && zwave_nwk_nls_covered(p[DL_CMD])) {
		/* With NLS enabled, only S2 encrypted (5046 clause 4.2.7.1). */
		return;
	}

	if (IS_ENABLED(CONFIG_ZWAVE_NWK_CONTROLLER) && nwk->ctl != NULL) {
		zwave_ctl_rx(nwk->ctl, f, p, len);
	}

	/* Network commands sent singlecast only are ignored when received otherwise. */
	switch (p[DL_CMD]) {
	case ZWAVE_CMD_TRANSFER_PRESENTATION:
		if (nwk->learning && !nwk->smart_start && !nwk->learn_included && len > DL_PARAM &&
		    (p[DL_PARAM] & (nwk->node_id != ZWAVE_NODE_ID_UNINIT && !nwk->learn_update
					    ? TP_OPT_EXCLUDE
					    : TP_OPT_INCLUDE))) {
			/* A joining node asks for no MAC ACK (5006 clause 4.5.4.1). */
			(void)zwave_nwk_send_nif(nwk, f->src, f->rate);
		}
		break;
	case ZWAVE_CMD_ASSIGN_ID:
		if (nwk->learning && !nwk->learn_update && !group && len >= ASSIGN_ID_LEN &&
		    p[ASSIGN_ID_NODE] <= ZWAVE_NODE_ID_MAX &&
		    /* A node in a network expects exclusion only (5006 clause 4.5.2). */
		    (nwk->node_id == ZWAVE_NODE_ID_UNINIT ||
		     p[ASSIGN_ID_NODE] == ZWAVE_NODE_ID_UNINIT)) {
			uint32_t home = sys_get_be32(&p[ASSIGN_ID_HOME]);
			uint8_t node = p[ASSIGN_ID_NODE];

			if (node == ZWAVE_NODE_ID_UNINIT || home == 0) {
				/* Either one alone is an exclusion too (5012 clause 3.20). */
				zwave_nwk_leave(nwk);
				if (home != 0) {
					zwave_nwk_set_address(nwk, home, ZWAVE_NODE_ID_UNINIT);
				}
				zwave_nwk_learn_end(nwk, ZWAVE_NWK_EVT_EXCLUDED);
			} else {
				/* A SmartStart inclusion ends the requests. */
				nwk->smart_start = false;
				k_work_cancel_delayable(&nwk->smart_start_work);
				k_work_cancel_delayable(&nwk->learn_wide_work);
				zwave_nwk_set_address(nwk, home, node);
				nwk->learn_included = true;
				/* SmartStart runs without it until here. */
				restart_learn_timeout(nwk);
				/* The rest of the inclusion comes when it comes. */
				update_sleep(nwk);
			}
		}
		break;
	case ZWAVE_CMD_REQUEST_NODE_INFO:
		if (!group) {
			uint8_t nif[ZWAVE_RADIO_MAX_FRAME_SIZE];
			int nif_len = zwave_nwk_nif_encode(nwk->info, zwave_mac_ch3(&nwk->mac), nif,
							   sizeof(nif));

			zwave_nwk_heard(nwk);
			if (nwk->learning && !nwk->learn_included) {
				(void)zwave_nwk_send_nif(nwk, f->src, f->rate);
			} else if (nif_len > 0) {
				(void)zwave_nwk_send(nwk, f->src, nif, nif_len);
			}
		}
		break;
	case ZWAVE_CMD_FIND_NODES_IN_RANGE:
		if (!group) {
			find_nodes_in_range(nwk, f->src, p, len);
		}
		break;
	case ZWAVE_CMD_GET_NODES_IN_RANGE:
		if (!group) {
			get_nodes_in_range(nwk, f->src, p, len);
		}
		break;
	case ZWAVE_CMD_ASSIGN_RETURN_ROUTE:
	case ZWAVE_CMD_ASSIGN_SUC_RETURN_ROUTE:
		if (!group) {
			assign_return_route(nwk, p, len);
		}
		break;
	case ZWAVE_CMD_ASSIGN_RETURN_ROUTE_PRIORITY:
	case ZWAVE_CMD_ASSIGN_SUC_RETURN_ROUTE_PRIORITY:
		if (!group && nwk->ctl == NULL) {
			assign_priority_route(nwk, p, len);
		}
		break;
	case ZWAVE_CMD_LOST:
		if (!group && nwk->ctl == NULL && f->home_id == nwk->home_id && len > DL_PARAM) {
			forward_lost(nwk, f->src, p, len);
		}
		break;
	case ZWAVE_CMD_SET_NWI_MODE:
		/* A node that sleeps repeats nothing. */
		if (len < NWI_LEN || f->home_id != nwk->home_id ||
		    nwk->node_id == ZWAVE_NODE_ID_UNINIT || !zwave_nwk_always_on(nwk->info)) {
			break;
		}
		if (p[NWI_MODE] == NWI_MODE_ON) {
			set_nwi(nwk,
				p[NWI_TIMEOUT] != 0 ? p[NWI_TIMEOUT] : NWI_DEFAULT_TIMEOUT_MIN);
		} else if (p[NWI_MODE] == NWI_MODE_OFF) {
			set_nwi(nwk, 0);
		}
		break;
	default:
		/* NOP Power and the rest need nothing beyond the MAC ACK. */
		break;
	}
}

/** The Wake Up Interval of a routed frame's destination, from its header or extension, or 0. */
static uint16_t dst_wake_up_ms(const struct zwave_nwk_rhdr *h)
{
	if (h->ch3) {
		/* Always the 1000 ms setting (5006 clause 3.3.5.2). */
		return h->dst_wake_up != 0 ? ZWAVE_MAC_FL_1000MS : 0;
	}
	if (h->ext_len == 0 || h->ext_type != EXT_DST_WAKE_UP) {
		return 0;
	}
	if ((h->ext_body[0] & EXT_WAKE_UP_1000MS) != 0) {
		return ZWAVE_MAC_FL_1000MS;
	}

	return (h->ext_body[0] & EXT_WAKE_UP_250MS) != 0 ? ZWAVE_MAC_FL_250MS : 0;
}

/**
 * @brief Send a routed frame to its next hop and listen for that one to repeat it, or for the
 *	  destination to answer: the silent acknowledgement (5006 clause 4.5.1.3).
 *
 * @param nwk The network layer.
 * @param tx The frame; @c next_hop or @c ack_req set.
 * @param h Its routing header.
 * @return The result of @ref zwave_mac_send.
 */
static int send_hop(struct zwave_nwk *nwk, const struct zwave_mac_tx *tx,
		    const struct zwave_nwk_rhdr *h)
{
	int ret;

	k_mutex_lock(&nwk->hop_lock, K_FOREVER);
	nwk->hop.home_id = tx->home_id != 0 ? tx->home_id : nwk->home_id;
	nwk->hop.src = tx->keep_src ? tx->src : nwk->node_id;
	nwk->hop.dst = tx->dst;
	nwk->hop.seq = tx->seq;
	nwk->hop.reply = h->reply;
	nwk->hop.hops = h->hops;
	atomic_set(&nwk->hop_wanted, true);
	ret = zwave_mac_send(&nwk->mac, tx);
	atomic_set(&nwk->hop_wanted, false);
	k_mutex_unlock(&nwk->hop_lock);

	return ret;
}

/** Whether a received routed frame acknowledges the one @ref send_hop is sending. */
static bool is_silent_ack(const struct zwave_nwk *nwk, const struct zwave_mac_frame *f,
			  const struct zwave_nwk_rhdr *h)
{
	if (h->reply && !nwk->hop.reply) {
		/* A joining node answers on its new HomeID, this one's (5006 clause 4.5.4.2). */
		return (f->home_id == nwk->hop.home_id || f->home_id == nwk->home_id) &&
		       f->src == nwk->hop.dst && f->dst == nwk->hop.src;
	}
	if (f->home_id != nwk->hop.home_id || h->reply != nwk->hop.reply ||
	    f->src != nwk->hop.src || f->dst != nwk->hop.dst || f->seq != nwk->hop.seq) {
		return false;
	}

	return h->reply ? h->hops < nwk->hop.hops || h->hops == ZWAVE_NWK_HOPS_AT_SOURCE
			: h->hops > nwk->hop.hops;
}

/**
 * @brief Send nothing new while a reply is on its way back: a repeater hears both this node and
 *	  the one after the next, which do not hear each other, so that the frames would collide.
 *
 * shortcut: retransmissions on the way are not counted; follow the hops if that is not enough.
 *
 * @param nwk The network layer.
 * @param hops How many times the reply is still to be repeated.
 * @param rate Its data rate.
 */
static void reply_travels(struct zwave_nwk *nwk, uint8_t hops, enum zwave_radio_rate rate)
{
	k_mutex_lock(&nwk->lock, K_FOREVER);
	nwk->reply_until = k_uptime_get() + hops * reply_hop_ms[rate];
	k_mutex_unlock(&nwk->lock);
}

/** Wait until the last reply arrived; see @ref reply_travels. */
static void reply_wait(struct zwave_nwk *nwk)
{
	int64_t until;

	k_mutex_lock(&nwk->lock, K_FOREVER);
	until = nwk->reply_until;
	k_mutex_unlock(&nwk->lock);
	k_sleep(K_TIMEOUT_ABS_MS(until));
}

/**
 * @brief Send a Routed Acknowledgement or a Routed Error back along the route of @p f (5006
 *	  clauses 4.2.2.3.2 and 4.5.1.6), on behalf of its destination.
 *
 * @param nwk The network layer.
 * @param f The routed frame.
 * @param h Its routing header.
 * @param error Whether the frame failed at this repeater.
 */
static void send_reply(struct zwave_nwk *nwk, const struct zwave_mac_frame *f,
		       const struct zwave_nwk_rhdr *h, bool error)
{
	/* 5012 clauses 3.7.4 and 3.8.4 require what 5006 only recommends. */
	static const uint8_t rssi[EXT_ROUTED_RSSI_LEN] = {RSSI_UNAVAILABLE, RSSI_UNAVAILABLE,
							  RSSI_UNAVAILABLE, RSSI_UNAVAILABLE};
	const bool to_source = error && h->hops == 0;
	struct zwave_nwk_rhdr r = {
		.ch3 = f->ch3,
		.r_ack = !error,
		.r_err = error,
		.failed_hop = h->hops,
		.reply = true,
		.repeaters = h->repeaters,
		/* The previous repeater; the destination has Hops at the number of repeaters. */
		.hops = to_source ? ZWAVE_NWK_HOPS_AT_SOURCE : h->hops - 1,
		.ext_type = EXT_ROUTED_RSSI,
		.ext_len = error ? 0 : sizeof(rssi),
		.ext_body = rssi,
	};
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	struct zwave_mac_tx tx = {
		/* A node that just joined acknowledges on its new HomeID (5006 clause 4.5.4.2). */
		.home_id = error ? f->home_id : nwk->home_id,
		.dst = f->src,
		.keep_src = true,
		.src = f->dst,
		/* The routed frame's own number: Silicon Labs' nodes accept no other. */
		.seq = same_seq(nwk, f),
		.ack_req = to_source,
		.next_hop = to_source ? ZWAVE_NODE_ID_UNINIT : h->repeater[h->hops - 1],
		.routed = true,
		.channel = f->channel,
		.rate = f->rate,
		.payload = buf,
	};
	int len;

	memcpy(r.repeater, h->repeater, h->repeaters);
	len = zwave_nwk_rhdr_encode(&r, buf, sizeof(buf));
	if (len > 0) {
		tx.payload_len = len;
		(void)send_hop(nwk, &tx, &r);
		/*
		 * The first repeater, if any, was heard already. The source's ACK to the last
		 * one, which this node may not hear, is shorter than a hop but counts as one.
		 */
		reply_travels(nwk, to_source ? 0 : h->hops, f->rate);
	}
}

/**
 * @brief Repeat a routed frame (5006 clause 4.5.1.3.2): wake an FL destination first if the
 *	  frame says so, and return a Routed Error if the next hop does not take it.
 *
 * @param nwk The network layer.
 * @param f The frame.
 * @param h Its routing header; this node is the repeater at its Hops.
 * @param again Whether the frame was repeated before.
 */
static void repeat(struct zwave_nwk *nwk, const struct zwave_mac_frame *f,
		   const struct zwave_nwk_rhdr *h, bool again)
{
	const bool to_source = h->reply && h->hops == 0;
	const bool to_dst = !h->reply && h->hops + 1 == h->repeaters;
	struct zwave_nwk_rhdr sent = *h;
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	struct zwave_mac_tx tx = {
		.home_id = f->home_id,
		.dst = f->dst,
		.keep_src = true,
		.src = f->src,
		.seq = same_seq(nwk, f),
		.ack_req = to_source,
		.wake_up_ms = to_dst ? dst_wake_up_ms(h) : 0,
		.routed = true,
		.channel = f->channel,
		.rate = f->rate,
		.payload = buf,
		.payload_len = f->payload_len,
	};

	if (h->reply) {
		sent.hops = to_source ? ZWAVE_NWK_HOPS_AT_SOURCE : h->hops - 1;
	} else {
		sent.hops = h->hops + 1;
	}
	if (to_dst) {
		tx.next_hop = f->dst;
	} else if (!to_source) {
		tx.next_hop = h->repeater[sent.hops];
	}
	if (tx.wake_up_ms != 0) {
		/* The beam takes longer than the previous hop waits. */
		zwave_mac_ack(&nwk->mac, f);
		if (again) {
			return;
		}
	}

	memcpy(buf, f->payload, f->payload_len);
	buf[RH_HOPS_OFFSET] = (buf[RH_HOPS_OFFSET] & ~RH_HOPS) | FIELD_PREP(RH_HOPS, sent.hops);
	if (h->r_ack && h->ext_type == EXT_ROUTED_RSSI && h->ext_len == EXT_ROUTED_RSSI_LEN) {
		buf[h->ext_body - f->payload + h->hops] = f->rssi_dbm;
	}
	if (send_hop(nwk, &tx, &sent) != 0 && !h->reply) {
		send_reply(nwk, f, h, true);
	}
}

void zwave_nwk_set_last_route(struct zwave_nwk *nwk, uint8_t dst,
			      const struct zwave_nwk_route *route)
{
	int slot = -1;

	k_mutex_lock(&nwk->lock, K_FOREVER);
	for (int i = 0; i < ARRAY_SIZE(nwk->last_route) && slot < 0; i++) {
		if (nwk->last_route_dst[i] == dst) {
			slot = i;
		}
	}
	if (route == NULL) {
		if (slot >= 0) {
			nwk->last_route_dst[slot] = ZWAVE_NODE_ID_UNINIT;
		}
	} else if (!nwk->last_route_locked) {
		if (slot < 0) {
			slot = nwk->last_route_next;
			nwk->last_route_next = (slot + 1) % ARRAY_SIZE(nwk->last_route);
		}
		nwk->last_route_dst[slot] = dst;
		nwk->last_route[slot] = *route;
	}
	k_mutex_unlock(&nwk->lock);
}

/**
 * @brief The way back to the source of a repeated frame.
 *
 * @param repeater The repeaters the frame passed, in that order.
 * @param count Their number.
 * @param rate Its data rate.
 */
static struct zwave_nwk_route route_back(const uint8_t *repeater, uint8_t count,
					 enum zwave_radio_rate rate)
{
	struct zwave_nwk_route route = {
		.hops = count,
		.flags = FIELD_PREP(ZWAVE_NWK_ROUTE_RATE, rate + 1),
	};

	for (int i = 0; i < count; i++) {
		route.repeaters[i] = repeater[count - 1 - i];
	}

	return route;
}

/** Remember the way back to @p src; see @ref route_back. */
static void learn_route_back(struct zwave_nwk *nwk, uint8_t src, const uint8_t *repeater,
			     uint8_t count, enum zwave_radio_rate rate)
{
	const struct zwave_nwk_route route = route_back(repeater, count, rate);

	zwave_nwk_set_last_route(nwk, src, &route);
}

/** Handle a Routed NPDU (5006 clauses 4.2.2 and 4.5.1). */
static void handle_routed(struct zwave_nwk *nwk, const struct zwave_mac_frame *f)
{
	const bool own = f->home_id == nwk->home_id;
	const bool member = nwk->node_id != ZWAVE_NODE_ID_UNINIT;
	struct zwave_nwk_rhdr h;
	int hlen = zwave_nwk_rhdr_decode(f->payload, f->payload_len, f->ch3, &h);
	bool again;

	/* NWI mode repeats for joining nodes, whose HomeID is another (5006 clause 4.5.1.3.2). */
	if (hlen < 0 || !(own || nwk->nwi) || !(member || nwk->learning)) {
		return;
	}
	/* The previous hop missed the silent acknowledgement of the same frame. */
	again = f->src == nwk->routed_src && f->seq == nwk->routed_seq &&
		h.reply == nwk->routed_reply &&
		k_uptime_get() - nwk->routed_time < ROUTED_DUPLICATE_MS;

	if (member && h.hops < h.repeaters && h.repeater[h.hops] == nwk->node_id) {
		/* A node that sleeps does not repeat (5006 clause 3.3.5.2). */
		if (!zwave_nwk_always_on(nwk->info)) {
			return;
		}
		repeat(nwk, f, &h, again);
	} else if (own && !h.reply && h.hops == h.repeaters && f->dst == nwk->node_id) {
		if (member) {
			send_reply(nwk, f, &h, false);
			learn_route_back(nwk, f->src, h.repeater, h.repeaters, f->rate);
		}
		if (!again) {
			handle_dlpdu(nwk, f, &f->payload[hlen], f->payload_len - hlen);
		}
		if (!member) {
			/* Assign IDs, acknowledged from the network it joins this node to. */
			send_reply(nwk, f, &h, false);
			learn_route_back(nwk, f->src, h.repeater, h.repeaters, f->rate);
		}
	} else {
		return;
	}
	nwk->routed_src = f->src;
	nwk->routed_seq = f->seq;
	nwk->routed_reply = h.reply;
	nwk->routed_time = k_uptime_get();
}

/** Send an Explore Frame on, with @p h as its header and @p f for the rest. */
static void pass_explore(struct zwave_nwk *nwk, const struct zwave_mac_frame *f,
			 const struct zwave_nwk_ehdr *h)
{
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	const struct zwave_mac_tx tx = {
		.home_id = f->home_id,
		.dst = f->dst,
		.keep_src = true,
		.src = f->src,
		.seq = same_seq(nwk, f),
		.ack_req = f->ack_req,
		.explore = true,
		.channel = f->channel,
		.rate = f->rate,
		.payload = buf,
		.payload_len = f->payload_len,
	};
	int ret;

	memcpy(buf, f->payload, f->payload_len);
	zwave_nwk_ehdr_encode(h, buf);
	if (h->cmd == ZWAVE_NWK_EXPLORE_INCLUSION) {
		sys_put_be32(nwk->home_id, &buf[ZWAVE_NWK_EHDR_LEN]);
	}
	ret = zwave_mac_send(&nwk->mac, &tx);
	if (ret != 0) {
		LOG_WRN("Explore Frame not repeated: %d", ret);
	}
}

/** The backoff before an Explore Frame is due: repeat it. */
static void explore_repeat_fn(struct k_work *work)
{
	struct zwave_nwk_explore_repeat *r = CONTAINER_OF(k_work_delayable_from_work(work),
							  struct zwave_nwk_explore_repeat, work);
	struct zwave_nwk_ehdr h;

	r->item.f.payload = r->item.payload;
	if (r->nwk->node_id == ZWAVE_NODE_ID_UNINIT ||
	    zwave_nwk_ehdr_decode(r->item.payload, r->item.f.payload_len, &h) != 0) {
		return;
	}
	h.ttl--;
	h.repeater[h.repeaters++] = r->nwk->node_id;
	pass_explore(r->nwk, &r->item.f, &h);
}

/** Queue an Explore Frame to repeat it after the backoff (5006 clause 4.2.3.1.6). */
static void queue_explore(struct zwave_nwk *nwk, const struct zwave_mac_frame *f,
			  const struct zwave_nwk_ehdr *h)
{
	uint32_t wait_ms = sys_rand32_get() % (h->interval_ms + 1);

	if (!zwave_nwk_always_on(nwk->info) || h->ttl == 0 ||
	    h->repeaters >= ZWAVE_NWK_MAX_REPEATERS) {
		return;
	}
	if (h->repeaters > 0) {
		wait_ms = EXPLORE_BACKOFF_MS + EXPLORE_BACKOFF_HOP_MS * (h->repeaters - 1) +
			  2 * wait_ms;
	}
	ARRAY_FOR_EACH_PTR(nwk->explore_repeat, r) {
		if (!k_work_delayable_is_pending(&r->work)) {
			r->item.f = *f;
			memcpy(r->item.payload, f->payload, f->payload_len);
			k_work_schedule_for_queue(&nwk->workq, &r->work, K_MSEC(wait_ms));
			return;
		}
	}
	LOG_WRN("Explore Frame not repeated: queue full");
}

/** Whether an Explore Frame is new; it is not when asked again. */
static bool explore_is_new(struct zwave_nwk *nwk, const struct zwave_mac_frame *f)
{
	const int64_t now = k_uptime_get();

	ARRAY_FOR_EACH_PTR(nwk->explore_seen, e) {
		if (e->time != 0 && e->home_id == f->home_id && e->src == f->src &&
		    e->seq == f->seq && now - e->time < EXPLORE_DUPLICATE_MS) {
			return false;
		}
	}
	nwk->explore_seen[nwk->explore_seen_next] = (struct zwave_nwk_explore_id){
		.home_id = f->home_id,
		.src = f->src,
		.seq = f->seq,
		.time = now,
	};
	nwk->explore_seen_next = (nwk->explore_seen_next + 1) % ARRAY_SIZE(nwk->explore_seen);

	return true;
}

/** Return a Search Result over the route a Normal Explore Frame took (5006 clause 4.2.3.4). */
static void send_search_result(struct zwave_nwk *nwk, const struct zwave_mac_frame *f,
			       const struct zwave_nwk_ehdr *found)
{
	struct zwave_nwk_ehdr h = *found;
	uint8_t buf[ZWAVE_NWK_EHDR_LEN + ZWAVE_NWK_RESULT_LEN];
	uint8_t *result = &buf[ZWAVE_NWK_EHDR_LEN];
	const struct zwave_mac_tx tx = {
		.dst = f->src,
		.seq = next_seq(nwk),
		.explore = true,
		.channel = f->channel,
		.rate = f->rate,
		.payload = buf,
		.payload_len = sizeof(buf),
	};

	/* The TTL, the Repeater Count and the repeaters as received. */
	zwave_nwk_ehdr_encode(found, buf);
	memcpy(&result[ZWAVE_NWK_RESULT_COUNT],
	       &buf[ZWAVE_NWK_EHDR_LEN - ZWAVE_NWK_MAX_REPEATERS - 1], 1 + ZWAVE_NWK_MAX_REPEATERS);
	result[ZWAVE_NWK_RESULT_NODE] = f->src;
	result[ZWAVE_NWK_RESULT_HANDLE] = f->seq;

	h.cmd = ZWAVE_NWK_EXPLORE_RESULT;
	h.result = true;
	h.interval_ms = 0;
	zwave_nwk_ehdr_encode(&h, buf);
	(void)zwave_mac_send(&nwk->mac, &tx);
	reply_travels(nwk, found->repeaters, f->rate);
}

/** Handle an Explore NPDU (5006 clauses 4.2.3, 4.5.1.3.2 and 4.5.1.8). */
static void handle_explore(struct zwave_nwk *nwk, const struct zwave_mac_frame *f)
{
	const uint8_t *body = &f->payload[ZWAVE_NWK_EHDR_LEN];
	const bool own = f->home_id == nwk->home_id;
	struct zwave_nwk_ehdr h;

	if (nwk->node_id == ZWAVE_NODE_ID_UNINIT || (own && f->src == nwk->node_id) ||
	    zwave_nwk_ehdr_decode(f->payload, f->payload_len, &h) != 0) {
		return;
	}

	switch (h.cmd) {
	case ZWAVE_NWK_EXPLORE_NORMAL:
		if (!own || !explore_is_new(nwk, f)) {
			break;
		}
		if (f->dst != nwk->node_id) {
			queue_explore(nwk, f, &h);
		} else {
			send_search_result(nwk, f, &h);
			if (h.repeaters != 0) {
				learn_route_back(nwk, f->src, h.repeater, h.repeaters, f->rate);
			}
		}
		if (f->dst == nwk->node_id || f->dst == ZWAVE_NODE_ID_BROADCAST) {
			nwk->rx_route = route_back(h.repeater, h.repeaters, f->rate);
			handle_dlpdu(nwk, f, body, f->payload_len - ZWAVE_NWK_EHDR_LEN);
			nwk->rx_route.hops = 0;
		}
		break;
	case ZWAVE_NWK_EXPLORE_INCLUSION: {
		const uint32_t network = sys_get_be32(body);
		const bool ctl = IS_ENABLED(CONFIG_ZWAVE_NWK_CONTROLLER) && nwk->ctl != NULL &&
				 zwave_ctl_hears_all(nwk->ctl);

		if (!(nwk->nwi || ctl) || (network != 0 && network != nwk->home_id) ||
		    !explore_is_new(nwk, f)) {
			break;
		}
		if (nwk->nwi) {
			queue_explore(nwk, f, &h);
		}
		if (IS_ENABLED(CONFIG_ZWAVE_NWK_CONTROLLER) && ctl &&
		    f->payload_len >= ZWAVE_NWK_EHDR_LEN + ZWAVE_NWK_EHDR_HOME_LEN + DL_PARAM &&
		    body[ZWAVE_NWK_EHDR_HOME_LEN + DL_CC] == ZWAVE_CC_PROTOCOL) {
			nwk->rx_route = route_back(h.repeater, h.repeaters, f->rate);
			zwave_ctl_rx(nwk->ctl, f, &body[ZWAVE_NWK_EHDR_HOME_LEN],
				     f->payload_len - ZWAVE_NWK_EHDR_LEN - ZWAVE_NWK_EHDR_HOME_LEN);
			nwk->rx_route.hops = 0;
		}
		break;
	}
	case ZWAVE_NWK_EXPLORE_RESULT:
		if (!own) {
			break;
		}
		/* Stop (5006 clause 4.2.3.1.5). */
		ARRAY_FOR_EACH_PTR(nwk->explore_repeat, r) {
			k_work_cancel_delayable(&r->work);
		}
		/* The last repeater is the first to repeat, at once. */
		if (zwave_nwk_always_on(nwk->info) && f->dst != nwk->node_id && h.repeaters != 0 &&
		    h.repeater[h.repeaters - 1] == nwk->node_id) {
			h.ttl++;
			h.repeaters--;
			pass_explore(nwk, f, &h);
		}
		break;
	}
}

/**
 * @brief Whether a frame that is not on this node's HomeID, or not for it, matters.
 *
 * In learn mode, broadcasts and an exclusion by a foreign controller (5006 clause 4.5.5.2); for a
 * controller that adds or removes nodes, their Node Information Frames.
 */
static bool foreign_for_us(struct zwave_nwk *nwk, const struct zwave_mac_frame *f)
{
	if (IS_ENABLED(CONFIG_ZWAVE_NWK_CONTROLLER) && nwk->ctl != NULL &&
	    zwave_ctl_wants(nwk->ctl, f)) {
		return true;
	}
	if (!nwk->learning) {
		return false;
	}
	if (zwave_nwk_on_lr(nwk)) {
		return zwave_nwk_lr_is_exclusion(nwk, f);
	}

	return f->dst == ZWAVE_NODE_ID_BROADCAST ||
	       (nwk->node_id != ZWAVE_NODE_ID_UNINIT && f->dst == nwk->node_id &&
		f->header_type == ZWAVE_MAC_HDR_SINGLECAST && f->payload_len >= ASSIGN_ID_LEN &&
		f->payload[DL_CC] == ZWAVE_CC_PROTOCOL &&
		f->payload[DL_CMD] == ZWAVE_CMD_ASSIGN_ID);
}

/** Handle queued frames, in the network layer's thread. */
static void rx_work_fn(struct k_work *work)
{
	struct zwave_nwk *nwk = CONTAINER_OF(work, struct zwave_nwk, rx_work);
	struct zwave_nwk_rx_item item;

	while (k_msgq_get(&nwk->rxq, &item, K_NO_WAIT) == 0) {
		struct zwave_mac_frame *f = &item.f;
		bool for_us;

		f->payload = item.payload;
		if (item.secure) {
			zwave_nwk_secure_rx(nwk, f->src, f->payload, f->payload_len);
			continue;
		}
		if (f->header_type == ZWAVE_MAC_HDR_EXPLORE) {
			handle_explore(nwk, f);
			continue;
		}
		if (f->routed) {
			handle_routed(nwk, f);
			continue;
		}
		if (f->src > ZWAVE_NODE_ID_MAX &&
		    (nwk->ctl == NULL || f->rate != ZWAVE_RADIO_RATE_LR1)) {
			/*
			 * shortcut: the controller is the only peer of an end node in Long Range,
			 * take 16-bit sources when end nodes are to hear each other.
			 */
			continue;
		}
		/* Repeated frames say nothing about direct range. */
		if (f->home_id == nwk->home_id && f->rate != ZWAVE_RADIO_RATE_LR1) {
			nwk->last_rate[f->src] = f->rate + 1;
		}
		if (f->header_type == ZWAVE_MAC_HDR_MULTICAST) {
			for_us = f->dst != ZWAVE_NODE_ID_UNINIT && f->dst == nwk->node_id;
		} else {
			for_us = f->dst == nwk->node_id || f->dst == ZWAVE_NODE_ID_BROADCAST ||
				 f->dst == ZWAVE_NODE_ID_LR_BROADCAST;
			if (f->home_id == nwk->home_id && f->dst == nwk->node_id &&
			    f->rate != ZWAVE_RADIO_RATE_LR1) {
				zwave_nwk_set_last_route(nwk, f->src, NULL);
			}
		}
		if ((f->home_id == nwk->home_id && for_us) || foreign_for_us(nwk, f)) {
			handle_dlpdu(nwk, f, f->payload, f->payload_len);
		}
	}
}

/** Whether an Explore Frame is the Search Result @ref explore waits for; if so, take the route. */
static bool take_search_result(struct zwave_nwk *nwk, const struct zwave_mac_frame *f)
{
	const uint8_t *body = &f->payload[ZWAVE_NWK_EHDR_LEN];
	struct zwave_nwk_ehdr h;

	if (f->home_id != nwk->home_id || f->dst != nwk->node_id ||
	    zwave_nwk_ehdr_decode(f->payload, f->payload_len, &h) != 0 || !h.result ||
	    f->src != nwk->routed_ack_from || body[ZWAVE_NWK_RESULT_NODE] != nwk->node_id ||
	    body[ZWAVE_NWK_RESULT_HANDLE] != nwk->explore_seq ||
	    !atomic_cas(&nwk->explore_wanted, true, false)) {
		return false;
	}
	nwk->explore_route.hops = body[ZWAVE_NWK_RESULT_COUNT] & RESULT_REPEATERS;
	nwk->explore_route.flags = FIELD_PREP(ZWAVE_NWK_ROUTE_RATE, f->rate + 1);
	memcpy(nwk->explore_route.repeaters, &body[ZWAVE_NWK_RESULT_REPEATERS],
	       ZWAVE_NWK_MAX_REPEATERS);
	k_sem_give(&nwk->routed_ack_sem);

	return true;
}

/** MAC receive callback, in the radio's thread: match the acknowledgements, queue the rest. */
static void mac_rx(struct zwave_mac *mac, const struct zwave_mac_frame *f, void *user_data)
{
	struct zwave_nwk *nwk = user_data;
	struct zwave_nwk_rx_item item = {.f = *f};
	struct zwave_nwk_rhdr h;

	ARG_UNUSED(mac);

	if (f->home_id != nwk->home_id && !nwk->learning && nwk->ctl == NULL && !f->routed &&
	    f->header_type != ZWAVE_MAC_HDR_EXPLORE) {
		/* Heard because of NWI mode, which repeats those two only. */
		return;
	}

	if (f->header_type == ZWAVE_MAC_HDR_ACK && !f->routed) {
		/* Not queued: a controller sends many frames in a row, and hears others' ACKs. */
		if (f->home_id == nwk->home_id && f->src <= ZWAVE_NODE_ID_MAX &&
		    f->rate != ZWAVE_RADIO_RATE_LR1) {
			nwk->last_rate[f->src] = f->rate + 1;
		}
		return;
	}

	/* These complete a zwave_nwk_send() that may run in the network layer's thread. */
	if (f->header_type == ZWAVE_MAC_HDR_EXPLORE && take_search_result(nwk, f)) {
		return;
	}
	if (f->routed && zwave_nwk_rhdr_decode(f->payload, f->payload_len, f->ch3, &h) >= 0) {
		if (atomic_get(&nwk->hop_wanted) && is_silent_ack(nwk, f, &h)) {
			zwave_mac_silent_ack(&nwk->mac);
		}
		if (f->home_id == nwk->home_id && f->dst == nwk->node_id && h.reply &&
		    (h.r_ack || h.r_err) && h.hops == ZWAVE_NWK_HOPS_AT_SOURCE &&
		    f->src == nwk->routed_ack_from &&
		    atomic_cas(&nwk->routed_ack_wanted, true, false)) {
			nwk->routed_error = h.r_err;
			nwk->routed_failed_hop = h.failed_hop;
			nwk->routed_channel = f->channel;
			nwk->routed_rssi_dbm = f->rssi_dbm;
			memset(nwk->routed_repeater_rssi_dbm, ZWAVE_MAC_DBM_UNKNOWN,
			       sizeof(nwk->routed_repeater_rssi_dbm));
			if (h.ext_type == EXT_ROUTED_RSSI && h.ext_len == EXT_ROUTED_RSSI_LEN) {
				memcpy(nwk->routed_repeater_rssi_dbm, h.ext_body,
				       EXT_ROUTED_RSSI_LEN);
			}
			k_sem_give(&nwk->routed_ack_sem);
			return;
		}
		if (f->dst != nwk->node_id &&
		    (h.hops >= h.repeaters || h.repeater[h.hops] != nwk->node_id)) {
			/* Another hop's frame. */
			return;
		}
	}

	if (f->header_type == ZWAVE_MAC_HDR_MULTICAST) {
		/* The mask is gone when the queue is read. */
		item.f.mcast_mask = NULL;
		item.f.dst =
			zwave_mac_mcast_has(f, nwk->node_id) ? nwk->node_id : ZWAVE_NODE_ID_UNINIT;
	}
	memcpy(item.payload, f->payload, f->payload_len);
	if (k_msgq_put(&nwk->rxq, &item, K_NO_WAIT) != 0) {
		LOG_WRN("RX queue full, frame dropped");
		return;
	}
	k_work_submit_to_queue(&nwk->workq, &nwk->rx_work);
}

int zwave_nwk_init(struct zwave_nwk *nwk, const struct device *radio,
		   const struct zwave_nwk_node_info *info, const struct zwave_nwk_cb *cb)
{
	int ret;

	/* The thread outlives another call. */
	memset(nwk, 0, offsetof(struct zwave_nwk, workq));
	if (!nwk->workq_started) {
		const struct k_work_queue_config cfg = {.name = "zwave_nwk"};

		k_work_queue_start(&nwk->workq, nwk->workq_stack,
				   K_KERNEL_STACK_SIZEOF(nwk->workq_stack),
				   CONFIG_ZWAVE_NWK_THREAD_PRIORITY, &cfg);
		nwk->workq_started = true;
	}

	nwk->info = info;
	nwk->cb = cb;
	nwk->max_calculated = MAX_ROUTES;
	k_mutex_init(&nwk->lock);
	k_mutex_init(&nwk->hop_lock);
	k_mutex_init(&nwk->routed_lock);
	k_sem_init(&nwk->routed_ack_sem, 0, 1);
	k_msgq_init(&nwk->rxq, (char *)nwk->rxq_buf, sizeof(nwk->rxq_buf[0]),
		    ARRAY_SIZE(nwk->rxq_buf));
	k_work_init(&nwk->rx_work, rx_work_fn);
	k_work_init_delayable(&nwk->learn_timeout, learn_timeout_fn);
	k_work_init_delayable(&nwk->learn_wide_work, learn_wide_fn);
	k_work_init_delayable(&nwk->nwi_timeout, nwi_timeout_fn);
	k_work_init_delayable(&nwk->smart_start_work, smart_start_fn);
	ARRAY_FOR_EACH_PTR(nwk->explore_repeat, r) {
		r->nwk = nwk;
		k_work_init_delayable(&r->work, explore_repeat_fn);
	}

	ret = zwave_mac_init(&nwk->mac, radio, mac_rx, nwk);
	if (ret != 0) {
		return ret;
	}

	zwave_mac_set_sleeping(&nwk->mac, info->sleeping);

	return zwave_mac_set_fl(&nwk->mac, info->fl_interval_ms);
}

int zwave_nwk_start(struct zwave_nwk *nwk, uint32_t home_id, uint16_t node_id)
{
	if (home_id == 0) {
		zwave_nwk_leave(nwk);
	} else {
		zwave_nwk_set_address(nwk, home_id, node_id);
	}

	return zwave_mac_start(&nwk->mac);
}

int zwave_nwk_learn_mode(struct zwave_nwk *nwk, bool on)
{
	return nwk->ctl != NULL ? -ENOTSUP : zwave_nwk_learn(nwk, on);
}

int zwave_nwk_learn(struct zwave_nwk *nwk, bool on)
{
	if (nwk->smart_start) {
		/* Classic learn mode stops the SmartStart requests (5006 clause 4.5.4.3.2). */
		zwave_nwk_smart_start_stop(nwk);
	}
	if (!on) {
		if (nwk->learning) {
			zwave_nwk_learn_end(nwk, -1);
		}
		return 0;
	}

	if (nwk->learn_included) {
		zwave_nwk_learn_end(nwk, ZWAVE_NWK_EVT_INCLUDED);
	}
	nwk->learning = true;
	update_sleep(nwk);
	zwave_nwk_update_promiscuous(nwk);
	zwave_mac_set_ack_any_home(&nwk->mac, nwk->node_id != ZWAVE_NODE_ID_UNINIT);
	restart_learn_timeout(nwk);
	if (zwave_nwk_on_lr(nwk)) {
		k_work_reschedule_for_queue(&nwk->workq, &nwk->learn_wide_work, LEARN_WIDE_GAP);
		return zwave_nwk_lr_exclude_request(nwk);
	}
	k_work_reschedule_for_queue(&nwk->workq, &nwk->learn_wide_work, LEARN_CLASSIC_TIME);

	/* Without waiting for a Transfer Presentation (5006 clause 4.5.4.1). */
	return zwave_nwk_send_nif(nwk, ZWAVE_NODE_ID_BROADCAST, zwave_nwk_default_rate(nwk));
}

int zwave_nwk_learn_wide(struct zwave_nwk *nwk)
{
	if (!nwk->learning || nwk->smart_start) {
		return -EALREADY;
	}
	k_work_reschedule_for_queue(&nwk->workq, &nwk->learn_wide_work, K_NO_WAIT);

	return 0;
}

int zwave_nwk_secure_rx_queue(struct zwave_nwk *nwk, uint16_t src, const uint8_t *data, uint8_t len)
{
	struct zwave_nwk_rx_item item = {
		.f = {.src = src, .payload_len = len},
		.secure = true,
	};

	if (!is_node(src) || len > sizeof(item.payload)) {
		return -EINVAL;
	}
	memcpy(item.payload, data, len);
	if (k_msgq_put(&nwk->rxq, &item, K_NO_WAIT) != 0) {
		return -ENOMEM;
	}
	k_work_submit_to_queue(&nwk->workq, &nwk->rx_work);

	return 0;
}

bool zwave_nwk_last_route(struct zwave_nwk *nwk, uint16_t dst, struct zwave_nwk_route *route)
{
	const uint8_t rate = dst <= ZWAVE_NODE_ID_MAX ? nwk->last_rate[dst] : 0;
	bool found = false;

	k_mutex_lock(&nwk->lock, K_FOREVER);
	for (int i = 0; i < ARRAY_SIZE(nwk->last_route) && !found; i++) {
		if (dst != ZWAVE_NODE_ID_UNINIT && nwk->last_route_dst[i] == dst) {
			*route = nwk->last_route[i];
			found = true;
		}
	}
	k_mutex_unlock(&nwk->lock);
	if (!found && rate != 0 && (rate & RATE_FAILED) == 0) {
		*route = (struct zwave_nwk_route){.flags = FIELD_PREP(ZWAVE_NWK_ROUTE_RATE, rate)};
		found = true;
	}

	return found;
}

/** The data rate for @p route: the one it worked at, or that of its first hop. */
static enum zwave_radio_rate route_rate(struct zwave_nwk *nwk, uint8_t dst,
					const struct zwave_nwk_route *route)
{
	const uint8_t known = FIELD_GET(ZWAVE_NWK_ROUTE_RATE, route->flags);

	if (known != 0) {
		return known - 1;
	}

	return rate_to(nwk, route->hops != 0 ? route->repeaters[0] : dst);
}

/** Tell where a route failed, or what the Routed Acknowledgement brought; @c routed_lock held. */
static void report_routed(const struct zwave_nwk *nwk, uint8_t dst,
			  const struct zwave_nwk_route *route, int hop_ret, int ret,
			  struct zwave_nwk_tx_report *report)
{
	if (ret == 0) {
		report->mac.ack_channel = nwk->routed_channel;
		report->mac.ack_rssi_dbm = nwk->routed_rssi_dbm;
		memcpy(report->repeater_rssi_dbm, nwk->routed_repeater_rssi_dbm,
		       sizeof(report->repeater_rssi_dbm));
	} else if (hop_ret != 0) {
		report->failed_after = nwk->node_id;
		report->failed_before = route->repeaters[0];
	} else if (nwk->routed_error && nwk->routed_failed_hop < route->hops) {
		report->failed_after = route->repeaters[nwk->routed_failed_hop];
		report->failed_before = nwk->routed_failed_hop + 1 < route->hops
						? route->repeaters[nwk->routed_failed_hop + 1]
						: dst;
	}
}

/**
 * @brief Send over a route and wait for the Routed Acknowledgement.
 *
 * @param nwk The network layer.
 * @param home_id HomeID to send on, or 0 for this node's.
 * @param dst Destination NodeID.
 * @param route The route.
 * @param wake_up_ms Wake Up Interval of an FL destination the last repeater is to wake, or 0.
 * @param data The DLPDU.
 * @param len Its length.
 * @param report Told how it went, or NULL.
 * @return 0, -ETIMEDOUT, or an error of the MAC.
 */
static int send_routed(struct zwave_nwk *nwk, uint32_t home_id, uint8_t dst,
		       const struct zwave_nwk_route *route, uint16_t wake_up_ms,
		       const uint8_t *data, uint8_t len, struct zwave_nwk_tx_report *report)
{
	const uint8_t ext_body =
		wake_up_ms == ZWAVE_MAC_FL_250MS ? EXT_WAKE_UP_250MS : EXT_WAKE_UP_1000MS;
	const bool ch3 = zwave_mac_ch3(&nwk->mac);
	struct zwave_nwk_rhdr h = {
		.ch3 = ch3,
		.dst_wake_up = wake_up_ms != 0 ? ZWAVE_NWK_DST_WAKE_UP_FRAGMENTED : 0,
		.repeaters = route->hops,
		.ext_type = EXT_DST_WAKE_UP,
		.ext_len = wake_up_ms != 0 && !ch3 ? sizeof(ext_body) : 0,
		.ext_body = &ext_body,
	};
	/* A continuous beam is a little longer than the interval; twice that covers it. */
	const uint32_t beam_ms =
		ch3 && wake_up_ms != 0 ? ZWAVE_MAC_FRAGMENTED_BEAM_MS : 2 * wake_up_ms;
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	enum zwave_radio_rate rate = route_rate(nwk, dst, route);
	struct zwave_mac_tx tx = {
		.home_id = home_id,
		.dst = dst,
		.next_hop = route->repeaters[0],
		.routed = true,
		.channel = channel_for(nwk, rate),
		.rate = rate,
		.payload = buf,
		.info = report != NULL ? &report->mac : NULL,
	};
	int hop_ret;
	int hlen;
	int ret;

	memcpy(h.repeater, route->repeaters, route->hops);
	hlen = zwave_nwk_rhdr_encode(&h, buf, sizeof(buf));
	if (hlen < 0 || hlen + len > sizeof(buf)) {
		return -EINVAL;
	}
	memcpy(&buf[hlen], data, len);
	tx.payload_len = hlen + len;

	k_mutex_lock(&nwk->routed_lock, K_FOREVER);
	tx.seq = next_seq(nwk);
	nwk->routed_ack_from = dst;
	nwk->routed_error = false;
	k_sem_reset(&nwk->routed_ack_sem);
	atomic_set(&nwk->routed_ack_wanted, true);
	hop_ret = send_hop(nwk, &tx, &h);
	ret = hop_ret;
	if (ret == 0 &&
	    (k_sem_take(&nwk->routed_ack_sem,
			K_MSEC(CONFIG_ZWAVE_NWK_ROUTED_ACK_TIMEOUT_MS + beam_ms)) != 0 ||
	     nwk->routed_error)) {
		ret = -ETIMEDOUT;
	}
	atomic_set(&nwk->routed_ack_wanted, false);
	if (report != NULL) {
		report_routed(nwk, dst, route, hop_ret, ret, report);
	}
	k_mutex_unlock(&nwk->routed_lock);

	return ret;
}

/** Whether two routes have the same repeaters. */
static bool same_route(const struct zwave_nwk_route *a, const struct zwave_nwk_route *b)
{
	return a->hops == b->hops && memcmp(a->repeaters, b->repeaters, a->hops) == 0;
}

/** Add a route to @p list, or its data rate if it is in there; @return the new length. */
static uint8_t add_route(struct zwave_nwk_route *list, uint8_t count,
			 const struct zwave_nwk_route *route)
{
	for (uint8_t i = 0; i < count; i++) {
		if (same_route(&list[i], route)) {
			/* Only one of them can have it: the last one that worked. */
			if ((list[i].flags & ZWAVE_NWK_ROUTE_RATE) == 0) {
				list[i].flags |= route->flags & ZWAVE_NWK_ROUTE_RATE;
			}
			return count;
		}
	}
	list[count] = *route;

	return count + 1;
}

/**
 * @brief The routes to try towards @p dst, in order (5006 clause 4.5.1.3): the priority route,
 *	  the last one that worked, direct range, then the calculated ones on a
 *	  controller or the return routes.
 *
 * @param nwk The network layer.
 * @param dst Destination NodeID.
 * @param list Filled in; 0 hops for direct range.
 * @param wake_up_ms Set to the Wake Up Interval of an FL destination, or 0.
 * @return Their number.
 */
static uint8_t candidates(struct zwave_nwk *nwk, uint8_t dst,
			  struct zwave_nwk_route list[MAX_CANDIDATES], uint16_t *wake_up_ms)
{
	struct zwave_nwk_route found[MAX_ROUTES] = {0};
	uint8_t n_found = 0;
	uint8_t n = 0;

	*wake_up_ms = 0;
	k_mutex_lock(&nwk->lock, K_FOREVER);
	for (int i = 0; i < CONFIG_ZWAVE_NWK_RETURN_ROUTE_DESTS && nwk->ctl == NULL; i++) {
		for (int r = 0; r < CONFIG_ZWAVE_NWK_RETURN_ROUTES; r++) {
			if (nwk->route_dst[i] == dst) {
				found[n_found++] = nwk->routes[i][r];
				*wake_up_ms = MAX(*wake_up_ms, nwk->routes[i][r].wake_up_ms);
				if ((nwk->routes[i][r].flags & ZWAVE_NWK_ROUTE_PRIORITY) != 0) {
					n = add_route(list, n, &nwk->routes[i][r]);
				}
			}
		}
	}
	if (IS_ENABLED(CONFIG_ZWAVE_NWK_CONTROLLER) && nwk->ctl != NULL &&
	    zwave_ctl_priority_route(nwk->ctl, dst, &found[0])) {
		n = add_route(list, n, &found[0]);
	}
	for (int i = 0; i < ARRAY_SIZE(nwk->last_route); i++) {
		if (nwk->last_route_dst[i] == dst) {
			n = add_route(list, n, &nwk->last_route[i]);
		}
	}
	n = add_route(list, n, &(const struct zwave_nwk_route){0});
	k_mutex_unlock(&nwk->lock);

	if (IS_ENABLED(CONFIG_ZWAVE_NWK_CONTROLLER) && nwk->ctl != NULL) {
		struct zwave_ctl_node node;

		n_found = zwave_ctl_routes(nwk->ctl, nwk->node_id, dst, found,
					   MIN(nwk->max_calculated, MAX_ROUTES));
		if (zwave_ctl_node(nwk->ctl, dst, &node) == 0) {
			*wake_up_ms = zwave_ctl_node_fl_interval_ms(&node);
		}
	}
	for (uint8_t i = 0; i < n_found; i++) {
		n = add_route(list, n, &found[i]);
	}

	return n;
}

/** Whether the sender gave a frame up. */
static bool given_up(const struct zwave_nwk_tx *tx)
{
	return tx->cancel != NULL && atomic_get(tx->cancel);
}

/** Send over @p route, or directly if it has no hops, unless it was given up; tell how it went. */
static int send_over(struct zwave_nwk *nwk, const struct zwave_nwk_tx *tx,
		     const struct zwave_nwk_route *route, uint16_t wake_up_ms,
		     struct zwave_nwk_tx_report *report)
{
	int ret;

	/* shortcut: an attempt under way goes on, some seconds at most; stop it if hosts mind. */
	if (given_up(tx)) {
		return -ECANCELED;
	}
	report->attempts++;
	report->failed_after = ZWAVE_NODE_ID_UNINIT;
	report->failed_before = ZWAVE_NODE_ID_UNINIT;
	report->route = *route;
	report->route.wake_up_ms = wake_up_ms;
	report->route.flags = (route->flags & ~ZWAVE_NWK_ROUTE_RATE) |
			      FIELD_PREP(ZWAVE_NWK_ROUTE_RATE, route_rate(nwk, tx->dst, route) + 1);
	if (route->hops != 0) {
		return send_routed(nwk, 0, tx->dst, route, wake_up_ms, tx->data, tx->len, report);
	}
	ret = send_direct_info(nwk, 0, 0, tx->dst, tx->data, tx->len, true,
			       route_rate(nwk, tx->dst, route), wake_up_ms, &report->mac);
	if (ret == -ETIMEDOUT) {
		report->failed_after = nwk->node_id;
		report->failed_before = tx->dst;
	}

	return ret;
}

int zwave_nwk_send_via(struct zwave_nwk *nwk, uint32_t home_id, uint8_t dst,
		       const struct zwave_nwk_route *route, const uint8_t *data, uint8_t len)
{
	reply_wait(nwk);

	return send_routed(nwk, home_id, dst, route, 0, data, len, NULL);
}

/**
 * @brief Whether to try @p route again, slower; it then has that data rate.
 *
 * shortcut: from 100 to 40 kbit/s only; go on to 9.6 if a link turns out to need it.
 */
static bool slow_down(struct zwave_nwk *nwk, uint8_t dst, struct zwave_nwk_route *route)
{
	const enum zwave_radio_rate slower = zwave_nwk_default_rate(nwk);

	if (route_rate(nwk, dst, route) <= slower) {
		return false;
	}
	if (route->hops != 0) {
		route->flags = (route->flags & ~ZWAVE_NWK_ROUTE_RATE) |
			       FIELD_PREP(ZWAVE_NWK_ROUTE_RATE, slower + 1);
	} else {
		nwk->last_rate[dst] |= RATE_FAILED;
	}

	return true;
}

/**
 * @brief Send in a Normal Explore Frame, wait for the Search Result and remember the route it
 *	  found (5006 clause 4.5.1.8).
 *
 * @param nwk The network layer.
 * @param tx The frame.
 * @param report Told the route found.
 * @return 0, -ETIMEDOUT, -ECANCELED, or an error of the MAC.
 */
static int explore(struct zwave_nwk *nwk, const struct zwave_nwk_tx *tx,
		   struct zwave_nwk_tx_report *report)
{
	const uint8_t dst = tx->dst;
	int64_t end;
	int ret;

	k_mutex_lock(&nwk->routed_lock, K_FOREVER);
	nwk->routed_ack_from = dst;
	nwk->explore_seq = next_seq(nwk);
	k_sem_reset(&nwk->routed_ack_sem);
	atomic_set(&nwk->explore_wanted, true);
	/* The answer comes without a beam. */
	zwave_mac_allow_sleep(&nwk->mac, false);
	ret = send_explore(nwk, ZWAVE_NWK_EXPLORE_NORMAL, 0, dst, false, nwk->explore_seq, tx->data,
			   tx->len);
	end = k_uptime_get() + CONFIG_ZWAVE_NWK_EXPLORE_TIMEOUT_MS;
	while (ret == 0 && k_sem_take(&nwk->routed_ack_sem, K_MSEC(GIVE_UP_CHECK_MS)) != 0) {
		if (given_up(tx)) {
			ret = -ECANCELED;
		} else if (k_uptime_get() >= end) {
			ret = -ETIMEDOUT;
		}
	}
	atomic_set(&nwk->explore_wanted, false);
	update_sleep(nwk);
	if (ret == 0) {
		zwave_nwk_set_last_route(nwk, dst,
					 nwk->explore_route.hops != 0 ? &nwk->explore_route : NULL);
		report->route = nwk->explore_route;
		report->failed_after = ZWAVE_NODE_ID_UNINIT;
		report->failed_before = ZWAVE_NODE_ID_UNINIT;
	}
	k_mutex_unlock(&nwk->routed_lock);

	return ret;
}

/** How @p route came to be among the @ref candidates of @p dst. */
static enum zwave_nwk_scheme scheme_of(struct zwave_nwk *nwk, uint8_t dst,
				       const struct zwave_nwk_route *route)
{
	struct zwave_nwk_route known;

	if ((route->flags & ZWAVE_NWK_ROUTE_PRIORITY) != 0 ||
	    (IS_ENABLED(CONFIG_ZWAVE_NWK_CONTROLLER) && nwk->ctl != NULL &&
	     zwave_ctl_priority_route(nwk->ctl, dst, &known) && same_route(&known, route))) {
		return ZWAVE_NWK_SCHEME_PRIORITY;
	}
	if (route->hops == 0) {
		return ZWAVE_NWK_SCHEME_DIRECT;
	}

	return zwave_nwk_last_route(nwk, dst, &known) && same_route(&known, route)
		       ? ZWAVE_NWK_SCHEME_LAST
		       : ZWAVE_NWK_SCHEME_CALCULATED;
}

/** Send a frame that no ACK is asked for: multicast, broadcast or to one node, directly. */
static int send_unacknowledged(struct zwave_nwk *nwk, const struct zwave_nwk_tx *tx,
			       struct zwave_nwk_tx_report *report)
{
	const enum zwave_radio_rate rate =
		tx->mcast_mask != NULL ? zwave_nwk_default_rate(nwk) : rate_to(nwk, tx->dst);
	const struct zwave_mac_tx frame = {
		.dst = tx->dst,
		.mcast_mask = tx->mcast_mask,
		.seq = next_seq(nwk),
		.channel = channel_for(nwk, rate),
		.rate = rate,
		.payload = tx->data,
		.payload_len = tx->len,
		.info = &report->mac,
	};

	report->attempts = 1;
	report->scheme = ZWAVE_NWK_SCHEME_DIRECT;
	report->route.flags = FIELD_PREP(ZWAVE_NWK_ROUTE_RATE, rate + 1);

	return zwave_mac_send(&nwk->mac, &frame);
}

/** Send a frame in Long Range: in direct range only. */
static int send_lr(struct zwave_nwk *nwk, const struct zwave_nwk_tx *tx,
		   struct zwave_nwk_tx_report *report)
{
	struct zwave_ctl_node node;
	int ret;

	report->attempts = 1;
	report->scheme = ZWAVE_NWK_SCHEME_DIRECT;
	ret = send_direct_info(nwk, 0, 0, tx->dst, tx->data, tx->len, tx->ack, ZWAVE_RADIO_RATE_LR1,
			       0, &report->mac);
	/* An FL node may still be awake: without the beam first, as in classic Z-Wave. */
	if (ret == -ETIMEDOUT && IS_ENABLED(CONFIG_ZWAVE_NWK_CONTROLLER) && nwk->ctl != NULL &&
	    zwave_ctl_node(nwk->ctl, tx->dst, &node) == 0) {
		report->route.wake_up_ms = zwave_ctl_node_fl_interval_ms(&node);
		if (report->route.wake_up_ms != 0 && !given_up(tx)) {
			report->attempts++;
			ret = send_direct_info(nwk, 0, 0, tx->dst, tx->data, tx->len, true,
					       ZWAVE_RADIO_RATE_LR1, report->route.wake_up_ms,
					       &report->mac);
		}
	}

	return ret;
}

/** What @ref zwave_nwk_send_tx does, with a report in any case. */
static int send_reported(struct zwave_nwk *nwk, const struct zwave_nwk_tx *tx,
			 struct zwave_nwk_tx_report *report)
{
	/* Of classic Z-Wave. */
	const uint8_t dst = tx->dst;
	struct zwave_nwk_route list[MAX_CANDIDATES] = {0};
	uint16_t wake_up_ms;
	uint8_t count;
	int ret;

	if (nwk->node_id == ZWAVE_NODE_ID_UNINIT) {
		return -ENOTCONN;
	}
	if (tx->len == 0 ||
	    (tx->mcast_mask == NULL && !is_node(tx->dst) && tx->dst != ZWAVE_NODE_ID_BROADCAST &&
	     tx->dst != ZWAVE_NODE_ID_LR_BROADCAST)) {
		return -EINVAL;
	}
	if (zwave_nwk_on_lr(nwk) || (tx->mcast_mask == NULL && tx->dst >= ZWAVE_NODE_ID_LR_MIN)) {
		return tx->mcast_mask != NULL ? -EINVAL : send_lr(nwk, tx, report);
	}
	reply_wait(nwk);
	if (tx->mcast_mask != NULL || dst == ZWAVE_NODE_ID_BROADCAST || !tx->ack) {
		return send_unacknowledged(nwk, tx, report);
	}

	count = candidates(nwk, dst, list, &wake_up_ms);
	if (!tx->route) {
		/* Direct range alone. */
		list[0] = (struct zwave_nwk_route){0};
		count = 1;
	}
	report->scheme = scheme_of(nwk, dst, &list[0]);
	/* An FL node may still be awake: without the beam first (5006 clause 4.2.2.2.1). */
	ret = wake_up_ms != 0 ? send_over(nwk, tx, &list[0], 0, report) : -ETIMEDOUT;
	if (ret == 0) {
		zwave_nwk_set_last_route(nwk, dst, list[0].hops != 0 ? &list[0] : NULL);
	}
	for (uint8_t i = 0; i < count && ret == -ETIMEDOUT; i++) {
		report->scheme = scheme_of(nwk, dst, &list[i]);
		ret = send_over(nwk, tx, &list[i], wake_up_ms, report);
		if (ret == -ETIMEDOUT && slow_down(nwk, dst, &list[i])) {
			ret = send_over(nwk, tx, &list[i], wake_up_ms, report);
		}
		if (ret == 0 || ret == -ETIMEDOUT) {
			zwave_nwk_set_last_route(nwk, dst,
						 ret == 0 && list[i].hops != 0 ? &list[i] : NULL);
		}
	}

	/*
	 * The MAC sent three times at least: nwkMinTransmitAttemptsBeforeExploreFrame. Or the
	 * channel was busy, and that of Explore Frames may be free.
	 */
	if (!tx->explore || (ret != -ETIMEDOUT && ret != -EBUSY)) {
		return ret;
	}
	if (given_up(tx)) {
		return -ECANCELED;
	}
	report->attempts++;
	report->scheme = ZWAVE_NWK_SCHEME_EXPLORE;

	return explore(nwk, tx, report);
}

int zwave_nwk_send_tx(struct zwave_nwk *nwk, const struct zwave_nwk_tx *tx)
{
	struct zwave_nwk_tx_report report = {
		.mac = {.ack_rssi_dbm = ZWAVE_MAC_DBM_UNKNOWN,
			.power_dbm = ZWAVE_MAC_DBM_UNKNOWN,
			.noise_dbm = ZWAVE_MAC_DBM_UNKNOWN,
			.ack_power_dbm = ZWAVE_MAC_DBM_UNKNOWN,
			.acked_rssi_dbm = ZWAVE_MAC_DBM_UNKNOWN,
			.ack_noise_dbm = ZWAVE_MAC_DBM_UNKNOWN},
	};
	int ret;

	memset(report.repeater_rssi_dbm, ZWAVE_MAC_DBM_UNKNOWN, sizeof(report.repeater_rssi_dbm));
	ret = send_reported(nwk, tx, &report);
	if (tx->report != NULL) {
		*tx->report = report;
	}

	return ret;
}

int zwave_nwk_send(struct zwave_nwk *nwk, uint16_t dst, const uint8_t *data, uint8_t len)
{
	const struct zwave_nwk_tx tx = {
		.dst = dst,
		.data = data,
		.len = len,
		.ack = true,
		.route = true,
		.explore = true,
	};

	return zwave_nwk_send_tx(nwk, &tx);
}

uint32_t zwave_nwk_home_id(const struct zwave_nwk *nwk)
{
	return nwk->home_id;
}

uint16_t zwave_nwk_node_id(const struct zwave_nwk *nwk)
{
	return nwk->node_id;
}

const struct zwave_nwk_route *zwave_nwk_return_route(const struct zwave_nwk *nwk, uint8_t dst,
						     uint8_t index)
{
	if (index >= CONFIG_ZWAVE_NWK_RETURN_ROUTES) {
		return NULL;
	}
	for (int i = 0; i < CONFIG_ZWAVE_NWK_RETURN_ROUTE_DESTS; i++) {
		if (nwk->route_dst[i] == dst && dst != ZWAVE_NODE_ID_UNINIT &&
		    nwk->routes[i][index].hops != 0) {
			return &nwk->routes[i][index];
		}
	}

	return NULL;
}

void zwave_nwk_get_routes(struct zwave_nwk *nwk, struct zwave_nwk_routes *routes)
{
	k_mutex_lock(&nwk->lock, K_FOREVER);
	memcpy(routes->dst, nwk->route_dst, sizeof(routes->dst));
	memcpy(routes->route, nwk->routes, sizeof(routes->route));
	k_mutex_unlock(&nwk->lock);
}

void zwave_nwk_set_routes(struct zwave_nwk *nwk, const struct zwave_nwk_routes *routes)
{
	k_mutex_lock(&nwk->lock, K_FOREVER);
	memcpy(nwk->route_dst, routes->dst, sizeof(nwk->route_dst));
	memcpy(nwk->routes, routes->route, sizeof(nwk->routes));
	k_mutex_unlock(&nwk->lock);
}

int zwave_nwk_smart_start(struct zwave_nwk *nwk, uint32_t nwi_home_id, uint32_t auth_home_id)
{
	nwk->nwi_home_id = nwi_home_id;
	nwk->auth_home_id = auth_home_id;
	if (nwk->node_id != ZWAVE_NODE_ID_UNINIT) {
		/* Already in a network: say so once (5006 clause 4.5.4.3.3). */
		uint8_t info[DL_PARAM + sizeof(uint32_t)] = {ZWAVE_CC_PROTOCOL,
							     ZWAVE_CMD_INCLUDED_NODE_INFO};

		if (zwave_nwk_on_lr(nwk)) {
			return zwave_nwk_lr_included_info(nwk);
		}
		sys_put_be32(nwi_home_id, &info[DL_PARAM]);
		return send_inclusion_request(nwk, 0, false, info, sizeof(info));
	}

	k_work_cancel_delayable(&nwk->learn_timeout);
	nwk->smart_start_step = SMART_START_LR_PRIME;
	nwk->smart_start_lr_asked = false;
	nwk->smart_start_requests = 0;
	nwk->learn_included = false;
	nwk->learning = true;
	nwk->smart_start = true;
	k_work_cancel_delayable(&nwk->learn_wide_work);
	zwave_nwk_update_promiscuous(nwk);
	/* An Assign IDs Command comes on the Auth HomeID (5006 clause 4.3.2.35). */
	zwave_nwk_set_address(nwk, auth_home_id, ZWAVE_NODE_ID_UNINIT);
	update_sleep(nwk);
	k_work_reschedule_for_queue(&nwk->workq, &nwk->smart_start_work, K_NO_WAIT);

	return 0;
}

void zwave_nwk_smart_start_stop(struct zwave_nwk *nwk)
{
	if (!nwk->smart_start) {
		return;
	}
	nwk->smart_start = false;
	k_work_cancel_delayable(&nwk->smart_start_work);
	if (!nwk->learn_included) {
		nwk->learning = false;
		zwave_nwk_leave(nwk);
	}
}

void zwave_nwk_keep_awake(struct zwave_nwk *nwk, bool on)
{
	nwk->keep_awake = on;
	update_sleep(nwk);
}

void zwave_nwk_set_nls(struct zwave_nwk *nwk, bool on)
{
	nwk->nls = on;
}

void zwave_nwk_secure_rx(struct zwave_nwk *nwk, uint16_t src, const uint8_t *data, uint8_t len)
{
	const struct zwave_mac_frame f = {
		.home_id = nwk->home_id,
		.src = src,
		.dst = nwk->node_id,
		.header_type = ZWAVE_MAC_HDR_SINGLECAST,
		.rate = rate_to(nwk, src),
	};

	if (len == 0 || data[DL_CC] != (f.rate == ZWAVE_RADIO_RATE_LR1 ? ZWAVE_CC_LONG_RANGE
								       : ZWAVE_CC_PROTOCOL)) {
		return;
	}
	nwk->rx_secure = true;
	handle_dlpdu(nwk, &f, data, len);
	nwk->rx_secure = false;
}
