/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Z-Wave MAC: transmission with CCA, ACK and retransmission, and receive filtering
 *	  (G.9959 clause 8.1.5, with errata 5004 clause 3.3).
 */

#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/random/random.h>
#include <zephyr/sys/util.h>
#include <zephyr/zwave/mac.h>

#include "mac_internal.h"

LOG_MODULE_REGISTER(zwave_mac, CONFIG_ZWAVE_MAC_LOG_LEVEL);

/** aPhyTurnaroundTimeRXTX, in µs (G.9959 Table 7-27). */
#define TURNAROUND_US 1000

/** aMacMaxFrameRetries (G.9959 Table 8-18). */
#define MAX_FRAME_RETRIES 2

/** aMacMinRetransmitDelay, in ms (G.9959 Table 8-19); the backoff is above it. */
#define MIN_RETRANSMIT_DELAY_MS 10

/** aMacMaxRetransmitDelay, in ms (G.9959 Table 8-19); the backoff is below it. */
#define MAX_RETRANSMIT_DELAY_MS 40

/** macCCARetryDuration default, in ms (G.9959 Table 8-20). */
#define CCA_RETRY_DURATION_MS 1100

/** Sequence numbers a sender uses: 0x1..0xF (G.9959 clause 8.1.3.3.7). */
#define SEQ_MIN        0x1
/** Highest sequence number a sender uses. */
#define SEQ_MAX        0xF
/** Sequence number a legacy node may put in any ACK (G.9959 clause 8.1.3.3.7). */
#define SEQ_LEGACY_ACK 0x0

/** aMacTransferAckTimeTX for channel configurations 1 and 2, in bits (G.9959 Table 8-19). */
static const uint16_t ack_bits[ZWAVE_RADIO_RATE_COUNT] = {
	[ZWAVE_RADIO_RATE_R1] = 168,
	[ZWAVE_RADIO_RATE_R2] = 248,
	[ZWAVE_RADIO_RATE_R3] = 416,
};

/** Bit rate of each data rate, in bit/s (G.9959 Table 7-2). */
static const uint32_t bit_rates[ZWAVE_RADIO_RATE_COUNT] = {
	[ZWAVE_RADIO_RATE_R1] = 9600,
	[ZWAVE_RADIO_RATE_R2] = 40000,
	[ZWAVE_RADIO_RATE_R3] = 100000,
};

/**
 * @brief How long to wait for an ACK: aMacMinAckWaitDuration (G.9959 Table 8-18) plus the
 *	  margin for the peer's software ACK path.
 *
 * @param rate Data rate of the MPDU.
 * @return Wait time.
 */
static k_timeout_t ack_wait(enum zwave_radio_rate rate)
{
	return K_USEC(TURNAROUND_US + (uint32_t)ack_bits[rate] * USEC_PER_SEC / bit_rates[rate] +
		      CONFIG_ZWAVE_MAC_ACK_WAIT_MARGIN_US);
}

/** A random backoff strictly between aMacMinRetransmitDelay and aMacMaxRetransmitDelay. */
static k_timeout_t backoff(void)
{
	return K_MSEC(MIN_RETRANSMIT_DELAY_MS + 1 +
		      sys_rand32_get() % (MAX_RETRANSMIT_DELAY_MS - MIN_RETRANSMIT_DELAY_MS - 1));
}

/**
 * @brief Transmit an encoded MPDU at the power its Low power bit asks for.
 *
 * @param mac The MAC.
 * @param channel Channel.
 * @param rate Data rate.
 * @param psdu The PSDU without FCS.
 * @param len Its length.
 * @param low_power Whether to use aMacTxPhyPowerLevelLow.
 * @param flags Radio transmit flags.
 * @return The result of @ref zwave_radio_tx.
 */
static int radio_tx(struct zwave_mac *mac, uint8_t channel, enum zwave_radio_rate rate,
		    const uint8_t *psdu, uint8_t len, bool low_power, uint32_t flags)
{
	int8_t dbm = low_power ? CONFIG_ZWAVE_MAC_TX_POWER_LOW_DBM
			       : CONFIG_ZWAVE_MAC_TX_POWER_NORMAL_DBM;

	if (dbm != mac->tx_power_dbm && zwave_radio_set_tx_power(mac->radio, dbm) == 0) {
		mac->tx_power_dbm = dbm;
	}

	return zwave_radio_tx(mac->radio, channel, rate, psdu, len, flags);
}

/**
 * @brief Acknowledge a singlecast MPDU (G.9959 clause 8.1.5.1.4.2).
 *
 * The radio leaves at least aPhyTurnaroundTimeRXTX between receiving and transmitting.
 *
 * @param mac The MAC.
 * @param rx The received MPDU.
 */
static void send_ack(struct zwave_mac *mac, const struct zwave_mac_frame *rx)
{
	const struct zwave_mac_frame ack = {
		.home_id = mac->home_id,
		.src = mac->node_id,
		.dst = rx->src,
		.header_type = ZWAVE_MAC_HDR_ACK,
		.low_power = rx->low_power,
		.seq = rx->seq,
	};
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	int len = zwave_mac_encode(&ack, rx->rate, buf, sizeof(buf));
	int ret;

	ret = radio_tx(mac, rx->channel, rx->rate, buf, len, rx->low_power, 0);
	if (ret != 0) {
		LOG_WRN("ACK to %u failed: %d", rx->src, ret);
	}
}

/**
 * @brief Whether an ACK is the one the pending transmission waits for (G.9959 clauses
 *	  8.1.3.3.7 and 8.1.5.1.4.3).
 *
 * @param mac The MAC.
 * @param f The received ACK MPDU.
 * @return true if it matches.
 */
static bool ack_matches(struct zwave_mac *mac, const struct zwave_mac_frame *f)
{
	return f->home_id == mac->home_id && f->src == mac->ack_src && f->dst == mac->node_id &&
	       (f->seq == mac->ack_seq || f->seq == SEQ_LEGACY_ACK);
}

/** Radio receive callback: filter, acknowledge and pass up (G.9959 clause 8.1.5.1.3). */
static void radio_rx(const struct device *dev, const struct zwave_radio_rx_frame *rx,
		     void *user_data)
{
	struct zwave_mac *mac = user_data;
	struct zwave_mac_frame f;
	bool for_us;

	ARG_UNUSED(dev);

	if (zwave_mac_decode(rx->psdu, rx->len, rx->rate, &f) != 0) {
		return;
	}
	f.channel = rx->channel;
	f.rssi_dbm = rx->rssi_dbm;

	if (f.header_type == ZWAVE_MAC_HDR_ACK && ack_matches(mac, &f) &&
	    atomic_cas(&mac->ack_wanted, true, false)) {
		k_sem_give(&mac->ack_sem);
	}

	if (f.header_type == ZWAVE_MAC_HDR_MULTICAST) {
		for_us = zwave_mac_mcast_has(&f, mac->node_id);
	} else {
		for_us = f.dst == mac->node_id || f.dst == ZWAVE_NODE_ID_BROADCAST;
	}
	for_us = for_us && f.home_id == mac->home_id && f.header_type != ZWAVE_MAC_HDR_ACK;

	/*
	 * Acknowledge what is addressed to this node, also in promiscuous mode and with NodeID 0:
	 * a node in learn mode listens to every HomeID yet acknowledges its Assign IDs Command.
	 */
	if (for_us && f.header_type == ZWAVE_MAC_HDR_SINGLECAST && f.ack_req &&
	    f.dst == mac->node_id) {
		send_ack(mac, &f);
	}

	/* Routed MPDUs go up for the network layer to repeat (G.9959 clause 8.1.3.3.5). */
	if (!mac->promiscuous && !for_us &&
	    !(f.routed && f.home_id == mac->home_id && f.header_type != ZWAVE_MAC_HDR_ACK)) {
		return;
	}

	if (mac->cb != NULL) {
		mac->cb(mac, &f, mac->user_data);
	}
}

int zwave_mac_init(struct zwave_mac *mac, const struct device *radio, zwave_mac_rx_cb_t cb,
		   void *user_data)
{
	if (!device_is_ready(radio)) {
		return -ENODEV;
	}

	*mac = (struct zwave_mac){
		.radio = radio,
		.cb = cb,
		.user_data = user_data,
		.region = ZWAVE_RADIO_REGION_EU,
		/* Unknown until the first transmission sets it. */
		.tx_power_dbm = INT8_MIN,
	};
	k_mutex_init(&mac->tx_lock);
	k_sem_init(&mac->ack_sem, 0, 1);

	return zwave_radio_set_region(radio, mac->region);
}

int zwave_mac_set_region(struct zwave_mac *mac, enum zwave_radio_region region)
{
	int ret;

	/* shortcut: channel configuration 3 has its own MPDU format; add it with JP/KR support. */
	if (region == ZWAVE_RADIO_REGION_JP || region == ZWAVE_RADIO_REGION_KR) {
		return -ENOTSUP;
	}
	if (mac->started) {
		return -EBUSY;
	}

	ret = zwave_radio_set_region(mac->radio, region);
	if (ret == 0) {
		mac->region = region;
	}

	return ret;
}

int zwave_mac_set_address(struct zwave_mac *mac, uint32_t home_id, uint8_t node_id)
{
	if (node_id > ZWAVE_NODE_ID_MAX) {
		return -EINVAL;
	}
	mac->home_id = home_id;
	mac->node_id = node_id;

	return 0;
}

void zwave_mac_set_promiscuous(struct zwave_mac *mac, bool on)
{
	mac->promiscuous = on;
}

int zwave_mac_start(struct zwave_mac *mac)
{
	int ret;

	if (mac->started) {
		return 0;
	}
	ret = zwave_radio_start(mac->radio, radio_rx, mac);

	if (ret == 0) {
		mac->started = true;
	}

	return ret;
}

int zwave_mac_stop(struct zwave_mac *mac)
{
	mac->started = false;

	return zwave_radio_stop(mac->radio);
}

/**
 * @brief Transmit after a clear CCA, trying again until macCCARetryDuration has passed
 *	  (G.9959 clause 8.1.5.1.1).
 *
 * @param mac The MAC.
 * @param tx The request.
 * @param psdu The encoded MPDU.
 * @param len Its length.
 * @return 0, -EBUSY (NO_CCA) or the radio's error.
 */
static int tx_with_cca(struct zwave_mac *mac, const struct zwave_mac_tx *tx, const uint8_t *psdu,
		       uint8_t len)
{
	int64_t deadline = k_uptime_get() + CCA_RETRY_DURATION_MS;
	int ret;

	while (true) {
		ret = radio_tx(mac, tx->channel, tx->rate, psdu, len, tx->low_power,
			       ZWAVE_RADIO_TX_CCA);
		if (ret != -EBUSY || k_uptime_get() >= deadline) {
			return ret;
		}
		k_sleep(backoff());
	}
}

int zwave_mac_send(struct zwave_mac *mac, const struct zwave_mac_tx *tx)
{
	const struct zwave_mac_frame f = {
		.home_id = tx->home_id != 0 ? tx->home_id : mac->home_id,
		.src = tx->keep_src ? tx->src : mac->node_id,
		.dst = tx->dst,
		.header_type = tx->explore ? ZWAVE_MAC_HDR_EXPLORE
			       : tx->mcast_mask != NULL ? ZWAVE_MAC_HDR_MULTICAST
							: ZWAVE_MAC_HDR_SINGLECAST,
		.routed = tx->routed,
		.ack_req = tx->ack_req,
		.low_power = tx->low_power,
		.speed_modified = tx->speed_modified,
		.seq = tx->seq,
		.mcast_mask = tx->mcast_mask,
		.payload = tx->payload,
		.payload_len = tx->payload_len,
	};
	uint8_t psdu[ZWAVE_RADIO_MAX_FRAME_SIZE];
	/* NodeID 0 is a node in learn mode, addressed during inclusion (5006 Figure 4.21). */
	bool to_node = tx->mcast_mask == NULL && tx->dst <= ZWAVE_NODE_ID_MAX;
	int len;
	int ret;

	if (!mac->started) {
		return -ENETDOWN;
	}
	if (tx->seq < SEQ_MIN || tx->seq > SEQ_MAX || tx->rate >= ZWAVE_RADIO_RATE_COUNT ||
	    (tx->explore && (tx->ack_req || tx->dst != ZWAVE_NODE_ID_BROADCAST)) ||
	    (tx->ack_req && !to_node) ||
	    (tx->mcast_mask == NULL && !to_node && tx->dst != ZWAVE_NODE_ID_BROADCAST)) {
		return -EINVAL;
	}
	len = zwave_mac_encode(&f, tx->rate, psdu, sizeof(psdu));
	if (len < 0) {
		return len;
	}

	k_mutex_lock(&mac->tx_lock, K_FOREVER);
	if (tx->ack_req) {
		mac->ack_src = tx->dst;
		mac->ack_seq = tx->seq;
		k_sem_reset(&mac->ack_sem);
		atomic_set(&mac->ack_wanted, true);
	}

	for (int attempt = 0; attempt <= MAX_FRAME_RETRIES; attempt++) {
		/* An ACK that arrives during the backoff still counts (errata 5004 3.3). */
		if (attempt > 0 && k_sem_take(&mac->ack_sem, backoff()) == 0) {
			ret = 0;
			break;
		}
		ret = tx_with_cca(mac, tx, psdu, len);
		if (ret != 0 || !tx->ack_req) {
			break;
		}
		ret = k_sem_take(&mac->ack_sem, ack_wait(tx->rate)) == 0 ? 0 : -ETIMEDOUT;
		if (ret == 0) {
			break;
		}
		LOG_DBG("no ACK from %u, attempt %d", tx->dst, attempt);
	}
	atomic_set(&mac->ack_wanted, false);
	k_mutex_unlock(&mac->tx_lock);

	return ret;
}
